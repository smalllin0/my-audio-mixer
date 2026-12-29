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

/// @brief N 路输入 × M 路输出的音频混音器
class MyAudioMixer {
public:

    /// @brief 初始化配置
    struct Config {
        PcmFormat   format{};                                                       // 统一 PCM 格式
        uint32_t    input_ring_frames = CONFIG_MY_AUDIO_MIXER_INPUT_RING_FRAMES;    // 每输入轨环形缓冲帧数
        uint32_t    pump_frames       = CONFIG_MY_AUDIO_MIXER_PUMP_FRAMES;          // 每拍处理帧数 = 帧时钟步长
        uint32_t    task_stack        = CONFIG_MY_AUDIO_MIXER_TASK_STACK;           // 内部驱动任务栈（字节）
        float       master_gain       = 1.0f;                                       // 主增益（矩阵与输出增益之后）
        UBaseType_t task_priority     = static_cast<UBaseType_t>(CONFIG_MY_AUDIO_MIXER_TASK_PRIORITY); // 驱动任务优先级

        uint8_t max_inputs  = CONFIG_MY_AUDIO_MIXER_MAX_INPUTS;   // 输入轨上限（不得超过 kMaxInputs）
        uint8_t max_outputs = CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS;  // 输出轨上限（不得超过 kMaxOutputs）
        int8_t  task_core   = CONFIG_MY_AUDIO_MIXER_TASK_CORE;    // 驱动任务核心，-1 = 不绑核
        bool    soft_clip   = true;                               // true=软限幅(tanh)，false=硬饱和截断
    };

    /// @brief 单步混音结果
    /// @note 决定驱动器是立即续跑还是按节拍等待
    enum class StepResult : uint8_t {
        kBusy,      // 本拍写出了非零数据（或部分帧），可立即继续下一拍
        kIdle,      // 本拍全静音，或输出 sink 无空间未写出（背压），由驱动器按帧时钟等待
        kStopped,   // 未 Start，Step 不工作
    };

    /// @brief 运行诊断计数
    struct Stats {
        uint32_t underrun_frames = 0;   // 输入轨欠载补静音的帧数累计
        uint32_t clip_samples    = 0;   // 求和超出 int16 范围的样本数累计
        uint32_t frames_out      = 0;   // 已写出的帧数累计
    };

    MyAudioMixer() = default;
    ~MyAudioMixer();
    MyAudioMixer(const MyAudioMixer&)            = delete;
    MyAudioMixer& operator=(const MyAudioMixer&) = delete;

    esp_err_t Init(const Config& cfg);
    esp_err_t Deinit();

    esp_err_t Start();
    esp_err_t Stop();


    esp_err_t AddInput(uint8_t id);
    esp_err_t RemoveInput(uint8_t id);
    AudioSink* InputSink(uint8_t id);
    size_t WriteInput(uint8_t id, const void* data, size_t len);
    esp_err_t ResetInput(uint8_t id);

    esp_err_t AddOutput(uint8_t id, AudioSink* sink);
    esp_err_t RemoveOutput(uint8_t id);


    esp_err_t SetGain(uint8_t in_id, uint8_t out_id, float gain);
    float     Gain(uint8_t in_id, uint8_t out_id) const;
    esp_err_t RampGain(uint8_t in_id, uint8_t out_id, float target, uint32_t fade_ms);

    esp_err_t SetInputMute(uint8_t in_id, bool mute);
    esp_err_t SetOutputMute(uint8_t out_id, bool mute);
    esp_err_t SetOutputGain(uint8_t out_id, float gain);   // 输出总增益（矩阵之后）
    void      SetMasterGain(float gain);
    float     MasterGain() const { return master_gain_.load(); }

    Stats stats() const;

    StepResult Step();

private:
    struct InputTrack;
    struct OutputTrack;

    /// @brief 增益矩阵单元（按帧线性渐变）
    struct GainCell {
        float    current  = 0.0f;   // 当前生效增益
        float    from     = 0.0f;   // 渐变起点
        float    to       = 0.0f;   // 渐变终点
        uint32_t elapsed  = 0;      // 已推进帧数
        uint32_t fade_len = 0;      // 渐变总帧数（0 = 无渐变）

        void Set(float g);                        
        void Ramp(float target, uint32_t frames); 
        float Tick();                             
    };

    static constexpr uint8_t kMaxInputs  = CONFIG_MY_AUDIO_MIXER_MAX_INPUTS;   // 编译期输入容量上限
    static constexpr uint8_t kMaxOutputs = CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS;  // 编译期输出容量上限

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
    std::atomic<TaskHandle_t> task_{nullptr};           // 内部驱动任务句柄，nullptr = 未运行

    bool              initialized_{false};      // Init 成功标志，保护所有 API
    std::atomic<bool> running_{false};          // Start 标志：控制线程写，Step/定时器回调跨线程读
    std::atomic<bool> task_exit_{false};        // 通知内部驱动任务退出（Stop 置位）

    static void TaskEntry(void* arg);  
    void TaskLoop();                   
};

#endif  // MY_AUDIO_MIXER_H
