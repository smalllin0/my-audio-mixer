#ifndef MY_AUDIO_MIXER_H
#define MY_AUDIO_MIXER_H

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "my_audio_sink.h"   // AudioSink / PcmFormat
#include "sdkconfig.h"
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
#include "esp_timer.h"
#endif

/// @brief N 路输入 × M 路输出的音频混音器
class MyAudioMixer {
public:

    /// @brief 驱动方式（须与 Kconfig 编译期选中的驱动一致）
    enum class Driver : uint8_t {
        kTask,        // 独立混音任务（CONFIG_MY_AUDIO_MIXER_DRIVER_TASK）
        kBackground,  // my-background 共享后台线程 + esp_timer 节拍（CONFIG_MY_AUDIO_MIXER_DRIVER_BG）
    };

    /// @brief 初始化配置
    struct Config {
        PcmFormat   format{};                                                       // 统一 PCM 格式
        uint32_t    input_ring_frames = CONFIG_MY_AUDIO_MIXER_INPUT_RING_FRAMES;    // 每输入轨环形缓冲帧数
        uint32_t    pump_frames       = CONFIG_MY_AUDIO_MIXER_PUMP_FRAMES;          // 每拍处理帧数 = 帧时钟步长
        uint32_t    task_stack        = CONFIG_MY_AUDIO_MIXER_TASK_STACK;           // 内部驱动任务栈（字节）
        float       master_gain       = 1.0f;                                       // 主增益（矩阵与输出增益之后）
        UBaseType_t task_priority     = static_cast<UBaseType_t>(CONFIG_MY_AUDIO_MIXER_TASK_PRIORITY); // 驱动任务优先级
        uint32_t    bg_tick_ms        = CONFIG_MY_AUDIO_MIXER_BG_TICK_MS;           // 后台驱动的周期节拍（毫秒）

        uint8_t max_inputs  = CONFIG_MY_AUDIO_MIXER_MAX_INPUTS;   // 输入轨上限（不得超过 kMaxInputs）
        uint8_t max_outputs = CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS;  // 输出轨上限（不得超过 kMaxOutputs）
        int8_t  task_core   = CONFIG_MY_AUDIO_MIXER_TASK_CORE;    // 驱动任务核心，-1 = 不绑核
        bool    soft_clip   = true;                               // true=软限幅(tanh)，false=硬饱和截断
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
        Driver  driver      = Driver::kBackground;               // 与编译期驱动一致
#else
        Driver  driver      = Driver::kTask;                     // 与编译期驱动一致
#endif
    };

    /// @brief 单步混音结果
    /// @note 决定驱动器是立即续跑还是按节拍等待
    enum class StepResult : uint8_t {
        kBusy,      // 本拍有非零数据产出，可立即继续下一拍
        kIdle,      // 本拍全静音（各输入欠载），由驱动器按帧时钟等待
        kStopped,   // 未 Start，Step 不工作
    };

    /// @brief 运行诊断计数
    struct Stats {
        uint32_t underrun_frames = 0;   // 输入轨欠载补静音的帧数累计
        uint32_t clip_samples    = 0;   // 求和超出 int16 范围的样本数累计
        uint32_t frames_out      = 0;   // 已写出的帧数累计
    };

    MyAudioMixer();
    ~MyAudioMixer();
    MyAudioMixer(const MyAudioMixer&)            = delete;
    MyAudioMixer& operator=(const MyAudioMixer&) = delete;

    esp_err_t Init(const Config& cfg);
    esp_err_t Deinit();

    /// @brief 启动：对各输出 sink 调 Open(format)，按需创建内部驱动任务
    /// @note 拓扑（AddInput/AddOutput）应在 Start 前配置完成
    esp_err_t Start();
    /// @brief 停止：停驱动任务、等其退出后再对各输出 sink 调 Close()
    esp_err_t Stop();


    esp_err_t AddInput(uint8_t id);
    esp_err_t RemoveInput(uint8_t id);
    AudioSink* InputSink(uint8_t id);
    size_t WriteInput(uint8_t id, const void* data, size_t len);
    /// @brief 清空某路输入轨已缓冲的数据（丢弃未消费的 PCM，不改变增益/静音/拓扑）
    /// @note 用于打断/重置流（例如 TTS 被取消）时丢弃残留帧，避免停播后继续吐出旧数据
    esp_err_t ResetInput(uint8_t id);

    esp_err_t AddOutput(uint8_t id, AudioSink* sink);
    esp_err_t RemoveOutput(uint8_t id);

    // ---- 增益矩阵 G[in][out]（0 = 静音/不路由，1 = 原样）----

    /// @brief 立即设置矩阵元素（取消正在进行的渐变）
    esp_err_t SetGain(uint8_t in_id, uint8_t out_id, float gain);
    /// @brief 读取矩阵元素当前生效值
    float     Gain(uint8_t in_id, uint8_t out_id) const;

    /// @brief 线性渐变到目标增益（fade_ms=0 立即生效），用于 ducking / 切轨，避免咔哒
    esp_err_t RampGain(uint8_t in_id, uint8_t out_id, float target, uint32_t fade_ms);

    esp_err_t SetInputMute(uint8_t in_id, bool mute);
    esp_err_t SetOutputMute(uint8_t out_id, bool mute);
    esp_err_t SetOutputGain(uint8_t out_id, float gain);   // 输出总增益（矩阵之后）
    void      SetMasterGain(float gain);
    float     MasterGain() const { return master_gain_.load(); }

    /// @brief 输出当前诊断计数
    Stats stats() const;

    /// @brief 推进一拍混音（无 RTOS 依赖，可脱离硬件单测）
    /// @note 内部驱动模式下由组件任务（kTask）或 my-background（kBackground）调用；
    ///       亦可完全关闭内部驱动、由宿主周期性调用。
    ///       一拍 = 取各输入一帧块 → 按帧推进渐变并做矩阵求和 → 写各输出 sink。
    /// @warning Step() 属重负载：写输出 sink 会阻塞等 DMA，每拍约 5 ms 持续占用执行线程。
    ///          kBackground 下它会占住共享后台线程，仅在确认后台无实时敏感任务时选用。
    StepResult Step();

private:
    /// @brief 输入轨：环形缓冲 + AudioSink 适配器（定义在 .cc）
    struct InputTrack;
    /// @brief 输出轨：AudioSink* + 输出增益/mute（定义在 .cc）
    struct OutputTrack;

    /// @brief 增益矩阵单元（按帧线性渐变）；20 字节，全 4 字节成员，本身无填充
    struct GainCell {
        float    current  = 0.0f;   // 当前生效增益
        float    from     = 0.0f;   // 渐变起点
        float    to       = 0.0f;   // 渐变终点
        uint32_t elapsed  = 0;      // 已推进帧数
        uint32_t fade_len = 0;      // 渐变总帧数（0 = 无渐变）

        void Set(float g);                        // 立即生效，取消渐变
        void Ramp(float target, uint32_t frames); // 从 current 线性渐变到 target
        float Tick();                             // 每帧调用一次，推进渐变并返回本帧生效增益
    };

    static constexpr uint8_t kMaxInputs  = CONFIG_MY_AUDIO_MIXER_MAX_INPUTS;   // 编译期输入容量上限
    static constexpr uint8_t kMaxOutputs = CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS;  // 编译期输出容量上限

    // ==================== 4 字节对齐成员（集中排布，消除内部填充）====================
    Config cfg_{};                                      // 配置信息，Init 后不变
    std::unique_ptr<InputTrack>  inputs_[kMaxInputs];   // N 条输入轨
    std::unique_ptr<OutputTrack> outputs_[kMaxOutputs]; // M 条输出轨
    GainCell gain_[kMaxInputs][kMaxOutputs];            // 增益矩阵 G[in][out]
    mutable std::mutex  api_mutex_;                     // 序列化拓扑变更与启停（控制线程）
    mutable std::mutex  stats_mutex_;                   // 保护 stats_
    mutable std::mutex  ctrl_mutex_;                    // 保护增益矩阵与输出轨增益/静音（跨线程设增益与 Step 互斥）
    std::vector<uint8_t> out_buf_;                      // 每拍输出暂存（Init 分配，Step 复用，避免音频路径反复堆分配）
    std::atomic<float>  master_gain_{1.0f};             // 主增益，可跨线程无锁读写
    Stats               stats_{};                       // 诊断计数（仅 Step/ stats 访问）
#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    std::atomic<TaskHandle_t> task_{nullptr};           // 内部驱动任务句柄，nullptr = 未运行
#endif
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    // ---- Driver::kBackground 专用成员（4 字节对齐）----
    mutable std::mutex    bg_mutex_;                      // 投递保护 bg_stopping_ / bg_gen_
    std::atomic<uint32_t> bg_queued_gen_{0};              // 已投递、未运行的 step 编号（去重）
    std::atomic<int>      bg_inflight_{0};                // 已投递的节点数（Stop/析构等待归零）
    uint32_t              bg_gen_ = 0;                    // step 编号
    esp_timer_handle_t    bg_timer_ = nullptr;            // 时钟句柄
#endif

    // ==================== 1 字节成员集中（块尾最多补 3 字节）====================
    bool              initialized_ = false;   // Init 成功标志，保护所有 API
    std::atomic<bool> running_{false};        // Start 标志：控制线程写，Step/定时器回调跨线程读
#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    std::atomic<bool> task_exit_{false};  // 通知内部驱动任务退出（Stop 置位）
#endif
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    std::atomic<bool> bg_stopping_{false};  // 是否结束（禁投 step）
    bool              bg_tick_running_ = false;  // 时钟启动标志
#endif

#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    static void TaskEntry(void* arg);  // FreeRTOS 任务入口
    void TaskLoop();                   // 周期调用 Step() 的驱动循环
#endif
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    struct BgStepTask;                 // my-background 任务节点（定义在 .cc）
    static void BgTimerCb(void* arg);
    void ScheduleBgStep();
    void OnBgStepRun(uint32_t gen);
    void OnBgStepGone(uint32_t gen);
    void StartBgTick();
    void StopBgTick();
#endif
};

#endif  // MY_AUDIO_MIXER_H
