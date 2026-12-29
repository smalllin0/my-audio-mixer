/// @file my_audio_mixer.cc
/// @brief MIMO 混音器实现：拓扑管理、增益矩阵淡变、8/16/24/32-bit 混音步进与可选驱动任务。
///
/// 阅读顺序建议：
///   1) InputTrack / OutputTrack / GainCell —— 看懂三个基本数据结构；
///   2) InputTrack::Sink —— 理解"输入轨伪装成 AudioSink"的适配器手法；
///   3) WriteInput —— 环形缓冲（SPSC）如何非阻塞写入并传递背压；
///   4) Step —— 核心：取一拍 → 逐帧矩阵求和 → 限幅 → 写输出；
///   5) Start / Stop / TaskLoop —— 帧时钟与驱动任务生命周期。

#include "my_audio_mixer.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>
#include <vector>

#include "esp_idf_version.h"
#include "esp_log.h"
#include "freertos/task.h"
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
#include "my_background.h"
#include "my_task.h"
#endif

static const char* TAG = "MyAudioMixer";

#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
// my-background 头只声明未定义 BgLock::mux；若宿主工程未定义，这里提供 weak 默认。
__attribute__((weak)) portMUX_TYPE BgLock::mux = portMUX_INITIALIZER_UNLOCKED;
constexpr const char* kBgTaskName = "MyAudioMixer";
#endif

namespace {
    inline uint32_t MsToFrames(uint32_t ms, uint32_t sample_rate)
    {
        // +500 -> 取到最近整数帧
        return static_cast<uint32_t>((static_cast<uint64_t>(ms) * sample_rate + 500) / 1000);
    }

    inline float Clamp01(float x)
    {
        return x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
    }


    inline float Load8(const uint8_t* p)
    {
        return static_cast<float>(static_cast<int32_t>(p[0]) - 128) / 128.0f;
    }
    inline float Load16(const uint8_t* p)
    {
        int16_t v;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<float>(v) / 32768.0f;
    }
    inline float Load24(const uint8_t* p)
    {
        const int32_t v = static_cast<int32_t>(p[0]) |
                          (static_cast<int32_t>(p[1]) << 8) |
                          (static_cast<int32_t>(static_cast<int8_t>(p[2])) << 16);
        return static_cast<float>(v) / 8388608.0f;
    }
    inline float Load32(const uint8_t* p)
    {
        int32_t v;
        std::memcpy(&v, p, sizeof(v));
        return static_cast<float>(v) / 2147483648.0f;
    }
    
    /// @brief 将数据归一化
    inline float LoadNormalized(const uint8_t* p, uint8_t bps)
    {
        switch (bps) {
            case 1: return Load8(p);
            case 2: return Load16(p);
            case 3: return Load24(p);
            default: return Load32(p);   // bps == 4
        }
    }

    // Store 用与 Load 相同的满量程因子 F = 2^(bits-1)，乘 x 后 clamp 到 [-F, F-1]，
    // 保证 Load/Store 对称（round-trip 误差 ≤ 1 LSB）。
    inline void Store8(uint8_t* p, float x)
    {
        int32_t u = static_cast<int32_t>(std::lround(x * 128.0f)) + 128;
        if (u < 0) u = 0;
        else if (u > 255) u = 255;
        p[0] = static_cast<uint8_t>(u);
    }
    inline void Store16(uint8_t* p, float x)
    {
        int32_t v = static_cast<int32_t>(std::lround(x * 32768.0f));
        if (v < -32768) v = -32768;
        else if (v > 32767) v = 32767;
        int16_t s = static_cast<int16_t>(v);
        std::memcpy(p, &s, sizeof(s));
    }
    inline void Store24(uint8_t* p, float x)
    {
        int32_t v = static_cast<int32_t>(std::lround(x * 8388608.0f));
        if (v < -8388608) v = -8388608;
        else if (v > 8388607) v = 8388607;
        const uint32_t u = static_cast<uint32_t>(v) & 0xFFFFFFu;  // 低 3 字节即小端补码
        p[0] = static_cast<uint8_t>(u);
        p[1] = static_cast<uint8_t>(u >> 8);
        p[2] = static_cast<uint8_t>(u >> 16);
    }
    inline void Store32(uint8_t* p, float x)
    {
        // float 只有 24 位尾数，32-bit 满量程换算用 double 避免精度损失与溢出
        long long d = std::llround(static_cast<double>(x) * 2147483648.0);
        if (d < -2147483648LL) d = -2147483648LL;
        else if (d > 2147483647LL) d = 2147483647LL;
        int32_t v = static_cast<int32_t>(d);
        std::memcpy(p, &v, sizeof(v));
    }

    /// @brief 还原
    inline void StoreNormalized(uint8_t* p, float x, uint8_t bps)
    {
        switch (bps) {
            case 1: Store8(p, x); break;
            case 2: Store16(p, x); break;
            case 3: Store24(p, x); break;
            default: Store32(p, x); break;
        }
    }
}  // namespace


/// @brief 输入音轨
/// @note 1 个输入轨 => 1 个环形缓冲(SPSC) + 1 个适配器
struct MyAudioMixer::InputTrack {

    /// @brief 适配器：让一条输入轨看起来像一个普通 AudioSink
    /// @note 这样 my-audio-player / MyPlayer 无需任何改动，直接把 sink 指向它即可。
    struct Sink : AudioSink {
        MyAudioMixer* owner = nullptr;  // 所属混音器，Write 时转发给 WriteInput
        uint8_t       id    = 0;        // 本轨在 inputs_[] 中的下标

        esp_err_t Open(const PcmFormat& fmt) override;   // 只校验格式一致性
        esp_err_t Pause() override { return ESP_OK; }    // 背压由 ring 满时部分写入自然形成
        esp_err_t Resume() override { return ESP_OK; }
        size_t    Write(const void* data, size_t len) override;
        esp_err_t Close() override { return ESP_OK; }
    };

    /// @brief 一拍只读视图
    /// @note 一拍 == 若干帧，一次step处理一拍（若干帧）
    struct View {
        const uint8_t* seg0 = nullptr;  // 第一段起点
        size_t         s0   = 0;        // 第一段样本数
        const uint8_t* seg1 = nullptr;  // 第二段起点（无回绕时为 nullptr）
        size_t         s1   = 0;        // 第二段样本数
        uint8_t        bps  = 2;        // 每样本字节数（bits_per_sample / 8）
        bool           valid = false;   // fill >= need 才有完整一拍；否则欠载全静音

        /// @brief 按下标取本拍第 s 个样本并归一化为
        /// @note 归一化输出 float ∈ [-1, 1]（s 范围 [0, s0+s1)）
        float Sample(size_t s) const
        {
            if (!valid) return 0.0f;
            const uint8_t* p = (s < s0) ? (seg0 + s * bps) : (seg1 + (s - s0) * bps);
            return LoadNormalized(p, bps);
        }
    };

    View Peek(size_t need, uint8_t bps);  
    void Consume(size_t need);             

    Sink                 sink;
    std::vector<uint8_t> ring;               // 环形缓冲（字节），容量 = input_ring_frames × 每帧字节数
    size_t               cap    = 0;         // 环形缓冲区大小
    size_t               r      = 0;         // 读偏移：下一拍从此处取数据
    size_t               w      = 0;         // 写偏移：生产者从此处放数据
    size_t               fill   = 0;         // 当前缓冲字节数（供 room = cap - fill 判断）
    bool                 active = false;     // 是否已 AddInput
    std::atomic<bool>    muted{false};       // 单轨静音（写入直接丢弃，不占缓冲）
    std::mutex           mtx;                // 读写锁
};

/// @brief 输出音轨
/// @note 一条输出音轨 => 底层 sink + 输出总增益 + mute
struct MyAudioMixer::OutputTrack {
    AudioSink* sink = nullptr;   // 真实输出
    float      gain = 1.0f;      // 输出后增益：过矩阵之后再乘一次
    bool       mute = false;     // 静音标志
};

// ---- GainCell：按帧线性淡变 ----
//       给定起点 from、终点 to、总帧数 fade_len，第 k 帧取
//       current = from + (to - from) × (k / fade_len)
// 每调一次 Tick() 前进一帧并返回本帧增益；fade_len == 0 表示无淡变、恒定 current。

/// @brief 立即设置增益值
/// @note 无渐变等特效，直接生效
void MyAudioMixer::GainCell::Set(float g)
{
    current = from = to = g;
    elapsed = 0;
    fade_len = 0;   // 取消淡变
}

/// @brief 渐变设置增益值
void MyAudioMixer::GainCell::Ramp(float target, uint32_t frames)
{
    from = current;          // 从"当前生效值"起步，避免中途改目标时跳变
    to   = target;
    elapsed = 0;
    fade_len = frames;
    if (fade_len == 0) current = to;
}

/// @brief 推进一帧渐变并返回本帧生效增益
float MyAudioMixer::GainCell::Tick()
{
    if (fade_len > 0) {
        if (elapsed >= fade_len) {
            current = to;    // 淡变结束，锁定终点
            fade_len = 0;
        } else {
            ++elapsed;
            current = from + (to - from) * (static_cast<float>(elapsed) / static_cast<float>(fade_len));
        }
    }
    return current;
}


/// @brief 输入音轨适配层Open
/// @note 将输入轨适配为上层的输出
esp_err_t MyAudioMixer::InputTrack::Sink::Open(const PcmFormat& fmt)
{
    if (owner == nullptr || !owner->initialized_) return ESP_ERR_INVALID_STATE;

    // 格式校验：输入格式必须与统一格式完全一致
    if (fmt != owner->cfg_.format) {
        ESP_LOGE(TAG, "输入 %u 格式不匹配", static_cast<unsigned>(id));
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

/// @brief 输入音轨适配层Write
/// @note 将桥接的 sink 软输出转发到音轨
size_t MyAudioMixer::InputTrack::Sink::Write(const void* data, size_t len)
{
    if (owner == nullptr) return 0;
    return owner->WriteInput(id, data, len);   // 转给混音器的写入逻辑
}

// ----------音轨缓冲读取、消费-----------

/// @brief 只读方式读取指定字节数
/// @note 不消费缓冲字节数
MyAudioMixer::InputTrack::View MyAudioMixer::InputTrack::Peek(size_t need, uint8_t bps)
{
    View v;
    v.bps = bps;
    std::lock_guard<std::mutex> lock(mtx);
    if (fill < need) return v;              // 欠载：保留残数据到下一拍，本拍全静音

    const size_t first = std::min(need, cap - r);
    v.seg0  = ring.data() + r;
    v.s0    = first / bps;
    if (need > first) {
        v.seg1 = ring.data();
        v.s1   = (need - first) / bps;
    }
    v.valid = true;
    return v;   
}

/// @brief 消费指定字节数
/// @note 与 Peek 一起使用
void MyAudioMixer::InputTrack::Consume(size_t need)
{
    std::lock_guard<std::mutex> lock(mtx);
    if (fill >= need) {
        r = (r + need) % cap;
        fill -= need;
    }
}

// ============================================================
// 后台驱动任务节点（仅 Driver::kBackground）
// ============================================================
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
struct MyAudioMixer::BgStepTask : BgTask {
    struct Data {
        MyAudioMixer* mixer;
        uint32_t      gen;
    };

    BgStepTask(MyAudioMixer* mixer, uint32_t gen)
    {
        emplace<Data>(mixer, gen);
    }

    ~BgStepTask() override
    {
        auto* d = get<Data>();
        if (d != nullptr && d->mixer != nullptr) {
            d->mixer->OnBgStepGone(d->gen);
        }
    }

protected:
    bool Run() override
    {
        auto* d = get<Data>();
        if (d != nullptr && d->mixer != nullptr) {
            d->mixer->OnBgStepRun(d->gen);
        }
        return false;   // 跑完即析构，由 esp_timer 周期节拍投递下一拍，不重排（避免忙轮询）
    }
};
#endif  // CONFIG_MY_AUDIO_MIXER_DRIVER_BG

// ============================================================
// MyAudioMixer
// ============================================================

MyAudioMixer::MyAudioMixer() = default;

MyAudioMixer::~MyAudioMixer()
{
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    // 1) 禁止再投递新 step；已在路上的定时器回调看到 bg_stopping_ 后直接返回
    {
        std::lock_guard<std::mutex> bg_lock(bg_mutex_);
        bg_stopping_.store(true);
    }
#endif
    Stop();
    Deinit();
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    // 2) 等已入队/正在执行的 step 全部走完，再停删定时器（保证回调不再碰 this）
    while (bg_inflight_.load() > 0) vTaskDelay(1);
    if (bg_timer_ != nullptr) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
        esp_timer_stop_blocking(bg_timer_, portMAX_DELAY);
#else
        esp_timer_stop(bg_timer_);
        vTaskDelay(pdMS_TO_TICKS(2));
#endif
        esp_timer_delete(bg_timer_);
        bg_timer_ = nullptr;
    }
#endif
}

/// @brief 初始化混音器
/// @note 保存配置、增益矩阵清零
///       必须在AddInput、AddOutput、Start之前调用
esp_err_t MyAudioMixer::Init(const Config& cfg)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (initialized_) return ESP_ERR_INVALID_STATE;

    const PcmFormat& f = cfg.format;
    if (f.sample_rate == 0 || f.bits_per_sample == 0 || f.channels == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    // 支持 8 / 16 / 24 / 32 bit PCM；其余位深不支持
    if (f.bits_per_sample != 8 && f.bits_per_sample != 16 &&
        f.bits_per_sample != 24 && f.bits_per_sample != 32) {
        ESP_LOGE(TAG, "unsupported bits_per_sample: %u", static_cast<unsigned>(f.bits_per_sample));
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (cfg.max_inputs == 0 || cfg.max_inputs > kMaxInputs ||
        cfg.max_outputs == 0 || cfg.max_outputs > kMaxOutputs ||
        cfg.input_ring_frames == 0 || cfg.pump_frames == 0) {
        return ESP_ERR_INVALID_ARG;
    }
#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    if (cfg.driver != Driver::kTask) {
        ESP_LOGE(TAG, "kBackground driver is not compiled in (select CONFIG_MY_AUDIO_MIXER_DRIVER_BG)");
        return ESP_ERR_NOT_SUPPORTED;
    }
#else  // CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    if (cfg.driver != Driver::kBackground) {
        ESP_LOGE(TAG, "kTask driver is not compiled in (select CONFIG_MY_AUDIO_MIXER_DRIVER_TASK)");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (cfg.bg_tick_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    // bg 驱动：先建好周期节拍定时器（Start 后按需启停）
    esp_timer_create_args_t args = {};
    args.callback        = &MyAudioMixer::BgTimerCb;
    args.arg             = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name            = "my_mixer";
    const esp_err_t terr = esp_timer_create(&args, &bg_timer_);
    if (terr != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_create failed: %s", esp_err_to_name(terr));
        bg_timer_ = nullptr;
        return terr;
    }
#endif

    cfg_ = cfg;
    master_gain_.store(cfg.master_gain);

    // 每拍输出缓冲按当前配置一次分配好，Step 复用（音频路径不做 per-step 堆分配）
    const size_t out_len = static_cast<size_t>(cfg.pump_frames) * cfg.format.channels *
                           (cfg.format.bits_per_sample / 8);
    out_buf_.assign(static_cast<size_t>(cfg.max_outputs) * out_len, 0);

    for (uint8_t i = 0; i < kMaxInputs; ++i) {
        for (uint8_t j = 0; j < kMaxOutputs; ++j) {
            gain_[i][j].Set(0.0f);   // 默认全静音，由调用方显式配置路由
        }
    }
    initialized_ = true;
    return ESP_OK;
}

/// @brief 去初始化，释放输入、输出
/// @note 必须在Stop()之后调用
esp_err_t MyAudioMixer::Deinit()
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_) return ESP_OK;
    if (running_) return ESP_ERR_INVALID_STATE;

    for (uint8_t i = 0; i < kMaxInputs; ++i) inputs_[i].reset();
    for (uint8_t j = 0; j < kMaxOutputs; ++j) outputs_[j].reset();
    initialized_ = false;
    return ESP_OK;
}

/// @brief 添加 1 条音轨
/// @note 独立分配环形缓冲区 
esp_err_t MyAudioMixer::AddInput(uint8_t id)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || id >= cfg_.max_inputs) return ESP_ERR_INVALID_ARG;
    if (inputs_[id]) return ESP_ERR_INVALID_STATE;

    auto tr = std::make_unique<InputTrack>();
    const size_t frame_bytes = static_cast<size_t>(cfg_.format.channels) * (cfg_.format.bits_per_sample / 8);
    tr->cap = static_cast<size_t>(cfg_.input_ring_frames) * frame_bytes;
    tr->ring.resize(tr->cap);
    tr->sink.owner = this;
    tr->sink.id    = id;
    tr->active     = true;
    inputs_[id] = std::move(tr);
    return ESP_OK;
}

/// @brief 移除 1 条音轨
/// @note 将清除该音轨增益 
esp_err_t MyAudioMixer::RemoveInput(uint8_t id)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || id >= cfg_.max_inputs) return ESP_ERR_INVALID_ARG;
    if (!inputs_[id]) return ESP_ERR_NOT_FOUND;
    inputs_[id].reset();
    for (uint8_t j = 0; j < cfg_.max_outputs; ++j) gain_[id][j].Set(0.0f);
    return ESP_OK;
}

/// @brief 获取音轨软输出适配层
/// @note 供上层使用
/// @return 不存在，返回 nullptr
AudioSink* MyAudioMixer::InputSink(uint8_t id)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || id >= cfg_.max_inputs || !inputs_[id]) return nullptr;
    return &inputs_[id]->sink;
}

/// @brief 向音轨推送 PCM 数据
/// @return 写入字节数，上层可由此进行调速
size_t MyAudioMixer::WriteInput(uint8_t id, const void* data, size_t len)
{
    if (!initialized_ || id >= cfg_.max_inputs || data == nullptr || len == 0) return 0;

    auto& tr = inputs_[id];
    if (!tr || !tr->active || tr->muted.load()) return 0;

    const uint8_t* src = static_cast<const uint8_t*>(data);
    std::lock_guard<std::mutex> lock(tr->mtx);
    // 环形缓冲写满时不覆盖旧数据，只写入剩余空间 room，返回实际字节数 n。——> 由上层进行调速
    const size_t room = tr->cap - tr->fill;
    const size_t n = std::min(len, room);
    
    // 分段处理回绕
    const size_t first = std::min(n, tr->cap - tr->w);
    std::memcpy(tr->ring.data() + tr->w, src, first);
    if (n > first) {
        std::memcpy(tr->ring.data(), src + first, n - first);
    }
    tr->w = (tr->w + n) % tr->cap;
    tr->fill += n;
    return n;
}

/// @brief 清空某路输入轨已缓冲的数据
/// @note 只重置读写指针与占用量，不释放 ring 内存、不改增益/静音/拓扑。
///       与 Step 的 Peek/Consume 通过轨道锁互斥；最坏情况下当前这一拍仍会输出旧数据（10ms 级）。
esp_err_t MyAudioMixer::ResetInput(uint8_t id)
{
    if (!initialized_ || id >= cfg_.max_inputs) return ESP_ERR_INVALID_ARG;
    auto& tr = inputs_[id];
    if (!tr) return ESP_ERR_NOT_FOUND;
    std::lock_guard<std::mutex> lock(tr->mtx);
    tr->r = 0;
    tr->w = 0;
    tr->fill = 0;
    return ESP_OK;
}

/// @brief 注册一个音频输出口
esp_err_t MyAudioMixer::AddOutput(uint8_t id, AudioSink* sink)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || id >= cfg_.max_outputs || sink == nullptr) return ESP_ERR_INVALID_ARG;
    if (outputs_[id]) return ESP_ERR_INVALID_STATE;
    outputs_[id] = std::make_unique<OutputTrack>();
    outputs_[id]->sink = sink;
    return ESP_OK;
}

/// @brief 移除一个音频输出口
/// @note 该输出口增益将被重置为 0
esp_err_t MyAudioMixer::RemoveOutput(uint8_t id)
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || id >= cfg_.max_outputs) return ESP_ERR_INVALID_ARG;
    if (!outputs_[id]) return ESP_ERR_NOT_FOUND;
    outputs_[id].reset();
    for (uint8_t i = 0; i < cfg_.max_inputs; ++i) gain_[i][id].Set(0.0f);
    return ESP_OK;
}

/// @brief 设置增益矩阵的增益值
/// @note 立即生效
esp_err_t MyAudioMixer::SetGain(uint8_t in_id, uint8_t out_id, float gain)
{
    if (in_id >= cfg_.max_inputs || out_id >= cfg_.max_outputs) return ESP_ERR_INVALID_ARG;
    if (!std::isfinite(gain) || gain < 0.0f) return ESP_ERR_INVALID_ARG;
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    gain_[in_id][out_id].Set(gain);
    return ESP_OK;
}

/// @brief 获取增益矩阵指定单元的增益值
float MyAudioMixer::Gain(uint8_t in_id, uint8_t out_id) const
{
    if (in_id >= cfg_.max_inputs || out_id >= cfg_.max_outputs) return 0.0f;
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    return gain_[in_id][out_id].current;
}

/// @brief 渐变设置增益矩阵的增益值
esp_err_t MyAudioMixer::RampGain(uint8_t in_id, uint8_t out_id, float target, uint32_t fade_ms)
{
    if (in_id >= cfg_.max_inputs || out_id >= cfg_.max_outputs) return ESP_ERR_INVALID_ARG;
    if (!std::isfinite(target) || target < 0.0f) return ESP_ERR_INVALID_ARG;
    const uint32_t frames = fade_ms == 0 ? 0 : MsToFrames(fade_ms, cfg_.format.sample_rate);
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    gain_[in_id][out_id].Ramp(target, frames);
    return ESP_OK;
}

/// @brief 设置输入轨静音
esp_err_t MyAudioMixer::SetInputMute(uint8_t in_id, bool mute)
{
    if (!initialized_ || in_id >= cfg_.max_inputs || !inputs_[in_id]) return ESP_ERR_INVALID_ARG;
    inputs_[in_id]->muted.store(mute);
    return ESP_OK;
}

/// @brief 设置输出轨静音
esp_err_t MyAudioMixer::SetOutputMute(uint8_t out_id, bool mute)
{
    if (!initialized_ || out_id >= cfg_.max_outputs || !outputs_[out_id]) return ESP_ERR_INVALID_ARG;
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    outputs_[out_id]->mute = mute;
    return ESP_OK;
}

/// @brief 设置输出轨增益
esp_err_t MyAudioMixer::SetOutputGain(uint8_t out_id, float gain)
{
    if (!initialized_ || out_id >= cfg_.max_outputs || !outputs_[out_id]) return ESP_ERR_INVALID_ARG;
    if (!std::isfinite(gain) || gain < 0.0f) return ESP_ERR_INVALID_ARG;
    std::lock_guard<std::mutex> lock(ctrl_mutex_);
    outputs_[out_id]->gain = gain;
    return ESP_OK;
}

/// @brief 设置主增益
void MyAudioMixer::SetMasterGain(float gain)
{
    master_gain_.store(std::isfinite(gain) && gain >= 0.0f ? gain : 0.0f);
}

/// @brief 获取统计信息
MyAudioMixer::Stats MyAudioMixer::stats() const
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

/// @brief 启动混音任务
esp_err_t MyAudioMixer::Start()
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!initialized_ || running_) return ESP_ERR_INVALID_STATE;

    bool any_output = false;
    for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
        if (!outputs_[j]) continue;
        any_output = true;
        const esp_err_t err = outputs_[j]->sink->Open(cfg_.format);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "输出轨 %u 打开失败: %s", static_cast<unsigned>(j), esp_err_to_name(err));
            for (uint8_t k = 0; k < j; ++k) {
                if (outputs_[k]) outputs_[k]->sink->Close();
            }
            return err;
        }
    }
    if (!any_output) ESP_LOGW(TAG, "未注册输出设备");
    
    running_ = true;
#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    task_exit_.store(false);
    const BaseType_t core = cfg_.task_core < 0 ? static_cast<BaseType_t>(tskNO_AFFINITY)
                                               : static_cast<BaseType_t>(cfg_.task_core);
    TaskHandle_t created = nullptr;
    if (pdPASS != xTaskCreatePinnedToCore(TaskEntry, "my_mixer", cfg_.task_stack,
                                          this, cfg_.task_priority, &created, core)) {
        running_ = false;
        for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
            if (outputs_[j]) outputs_[j]->sink->Close();
        }
        ESP_LOGE(TAG, "创建混音 FreeRTOS 任务失败");
        return ESP_ERR_NO_MEM;
    }
    task_.store(created);
#else  // CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    bg_stopping_.store(false);
    StartBgTick();      // 启动周期节拍
    ScheduleBgStep();   // 立即推进首拍，不必等第一个 tick
#endif
    return ESP_OK;
}


esp_err_t MyAudioMixer::Stop()
{
    std::lock_guard<std::mutex> lock(api_mutex_);
    if (!running_) return ESP_OK;
    running_ = false;
#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
    task_exit_.store(true);
    TaskHandle_t h = task_.load();
    if (h != nullptr) {
        xTaskNotifyGive(h);
        while (task_.load() != nullptr) vTaskDelay(1);   // 等任务退出后再关 sink
    }
#else  // CONFIG_MY_AUDIO_MIXER_DRIVER_BG
    // 1) 禁止再投递新 step；停周期节拍，避免定时器回调继续投递
    {
        std::lock_guard<std::mutex> bg_lock(bg_mutex_);
        bg_stopping_.store(true);
    }
    StopBgTick();
    // 2) 等已入队/正在执行的 step 全部走完后再关 sink（否则 Step 会写已关闭的 sink）
    while (bg_inflight_.load() > 0) vTaskDelay(1);
#endif
    for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
        if (outputs_[j]) outputs_[j]->sink->Close();
    }
    return ESP_OK;
}

// ============================================================
// 核心混音步进（8 / 16 / 24 / 32 bit）
//
// 一拍 Step() = 4 个阶段（读取与消费分离，消除 in_buf 拷贝与堆分配）：
//   [1] Peek：窥视每条输入轨一拍的只读视图（1~2 段，指向 ring 内部），不推进 r/fill；
//       欠载轨 valid=false（补静音），并累计 underrun。
//   [2] 求和：按帧推进淡变 → 对每条输出 bus，用矩阵 G[i][j] 加权求和所有输入
//       （统一在归一化 float ∈ [-1,1] 域），乘输出增益与主增益 → 限幅 → 按 bps 存字节。
//   [3] Consume：所有输出算完后，统一推进各轨 r/fill 消费这一拍，归还 ring 空间。
//   [4] 写出：写各输出 sink + 更新诊断计数。
//
// 为什么 Peek/Consume 分离能省掉 in_buf？
//   同一份输入样本要被 M 个输出按不同 G[i][j] 加权，但 Peek 期间 r/fill 不动，
//   ring 的未消费区对生产者不可写，视图稳定可读；M 路输出都从同一份视图取数，
//   最后 Consume 一次即可。零拷贝、零 per-step 输入缓冲分配。
//
// 为什么统一到 float 域？
//   求和与淡变与位深无关；位深差异收敛在 LoadNormalized / StoreNormalized 两端，
//   避免 N×M 种位深组合各写一套循环。
//
// 为什么按帧推进淡变而不是按样本？
//   淡变时长以"帧"计（MsToFrames），一帧内的所有声道共享同一个增益系数，
//   保证左右声道同步变化、不产生声道间相位差。
// ============================================================

/// @brief 混音步进
/// @note 支持 8 / 16 / 24 / 32 bit
MyAudioMixer::StepResult MyAudioMixer::Step()
{
    if (!running_) return StepResult::kStopped;

    const uint32_t frames  = cfg_.pump_frames;
    const uint32_t ch      = cfg_.format.channels;
    const uint8_t  bps     = static_cast<uint8_t>(cfg_.format.bits_per_sample / 8);  // 每样本字节数
    const size_t   samples = static_cast<size_t>(frames) * ch;   // 一拍的样本数（帧 × 声道）
    const size_t   need    = samples * bps;                      // 一拍的字节数
    const size_t   out_len = samples * bps;                      // 每路输出缓冲字节数
    const float    master  = master_gain_.load();
    const bool     clip    = cfg_.soft_clip;


    /// 1. 只读方式抓取每条音轨的数据
    InputTrack::View views[kMaxInputs];
    uint32_t underrun = 0;
    uint32_t clips = 0;
    bool out_active[kMaxOutputs] = {};
    bool any_output_data = false;

    // 增益矩阵与输出增益/静音由控制线程并发修改（SetGain/RampGain/…），
    // 这里对「取视图 + 逐帧求和」整段加锁，保证一拍内看到的增益变化是原子的；
    // 写 sink 可能阻塞等 DMA，放在锁外。
    {
        std::lock_guard<std::mutex> ctrl_lock(ctrl_mutex_);

        for (uint8_t i = 0; i < cfg_.max_inputs; ++i) {
            auto& tr = inputs_[i];
            if (!tr || tr->muted.load()) continue;
            views[i] = tr->Peek(need, bps);
            if (!views[i].valid) underrun += frames;   // 欠载：保留残数据到下一拍
        }

        // 2. 逐帧矩阵求和。g_now 缓存本帧各 (i,j) 的当前增益，避免同一帧内重复 Tick。
        float g_now[kMaxInputs][kMaxOutputs];
        for (uint8_t fr = 0; fr < frames; ++fr) {
            // 每帧推进一次淡变（Tick），取本帧增益供后续声道循环复用
            for (uint8_t i = 0; i < cfg_.max_inputs; ++i) {
                for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
                    g_now[i][j] = gain_[i][j].Tick();
                }
            }

            // 输出音轨
            for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
                if (!outputs_[j] || outputs_[j]->mute) continue;
                out_active[j] = true;

                const float og = outputs_[j]->gain;
                uint8_t* dst = out_buf_.data() + static_cast<size_t>(j) * out_len;
                for (uint32_t c = 0; c < ch; ++c) {

                    // 样本统一下标
                    const size_t s = static_cast<size_t>(fr) * ch + c;

                    // 求和：out[j][s] = Σ_i(views[i].Sample(s) × G[i][j]) × og × master
                    float acc = 0.0f;
                    for (uint8_t i = 0; i < cfg_.max_inputs; ++i) {
                        if (!views[i].valid) continue;
                        acc += views[i].Sample(s) * g_now[i][j];
                    }

                    // 输出增益、总增益
                    acc *= og * master;

                    // 防削波：多路相加可能超出满量程 [-1, 1]
                    // 软限幅 tanh：平滑压缩，听感更自然；硬饱和：直接截断。
                    float v = clip ? std::tanh(acc) : std::max(-1.0f, std::min(1.0f, acc));

                    if (std::fabs(acc) > 1.0f) ++clips;
                    StoreNormalized(dst + s * bps, v, bps);
                    if (v != 0.0f) any_output_data = true;
                }
            }
        }
    }

    // 3. 消费各轨数据（欠载轨不消费，防止 PCM 帧被撕裂）
    for (uint8_t i = 0; i < cfg_.max_inputs; ++i) {
        if (views[i].valid) inputs_[i]->Consume(need);
    }

    // 4. 输出。所有输出共用 any_output_data 判断：要么一起写、要么都不写
    for (uint8_t j = 0; j < cfg_.max_outputs; ++j) {
        if (out_active[j] && any_output_data) {
            uint8_t* src = out_buf_.data() + static_cast<size_t>(j) * out_len;
            outputs_[j]->sink->Write(src, out_len);
        }
    }

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.underrun_frames += underrun;
        stats_.clip_samples    += clips;
        stats_.frames_out      += frames;
    }
    return any_output_data ? StepResult::kBusy : StepResult::kIdle;
}

#if CONFIG_MY_AUDIO_MIXER_DRIVER_TASK
void MyAudioMixer::TaskEntry(void* arg)
{
    static_cast<MyAudioMixer*>(arg)->TaskLoop();
    vTaskDelete(nullptr);
}

void MyAudioMixer::TaskLoop()
{
    // 一拍 = pump_frames / sample_rate 秒，换算成 FreeRTOS tick。
    const TickType_t tick = pdMS_TO_TICKS(cfg_.pump_frames * 1000 / cfg_.format.sample_rate);
    for (;;) {
        if (task_exit_.load()) break;
        const StepResult r = Step();

        // 无数据睡
        if (r != StepResult::kBusy) ulTaskNotifyTake(pdTRUE, tick > 0 ? tick : 1);
    }
    task_.store(nullptr);   // Stop() 轮询此句柄变为 nullptr 后再关闭各输出 sink
}
#endif

// ============================================================
// 后台驱动（仅 Driver::kBackground）
//   esp_timer(ESP_TIMER_TASK) 周期触发 → 投递一个 BgStepTask 到 my-background，
//   由共享后台线程执行一拍 Step()。去重计数 bg_queued_gen_ 保证队列里最多一个
//   未开跑的 step，避免定时器节拍快于后台消费时堆积；bg_inflight_ 让 Stop/析构
//   能安全等到在途 step 走完再关闭 sink / 删除定时器。
// ============================================================
#if CONFIG_MY_AUDIO_MIXER_DRIVER_BG
void MyAudioMixer::ScheduleBgStep()
{
    std::lock_guard<std::mutex> lock(bg_mutex_);
    if (bg_stopping_.load() || !running_) return;
    if (bg_queued_gen_.load() != 0) return;   // 已有 step 待运行，节拍会看到
    if (++bg_gen_ == 0) bg_gen_ = 1;
    const uint32_t gen = bg_gen_;
    bg_queued_gen_.store(gen);
    bg_inflight_.fetch_add(1);
    if (!MyBackground::GetInstance().Schedule<BgStepTask>(kBgTaskName, this, gen)) {
        bg_inflight_.fetch_sub(1);
        bg_queued_gen_.store(0);
        ESP_LOGE(TAG, "Failed to schedule bg mix step (queue full?)");
    }
}

void MyAudioMixer::OnBgStepRun(uint32_t gen)
{
    uint32_t expected = gen;
    bg_queued_gen_.compare_exchange_strong(expected, 0);
    Step();   // 推进一拍；Stop 已置 running_=false 时 Step 直接返回 kStopped
}

void MyAudioMixer::OnBgStepGone(uint32_t gen)
{
    uint32_t expected = gen;
    bg_queued_gen_.compare_exchange_strong(expected, 0);
    bg_inflight_.fetch_sub(1);
}

void MyAudioMixer::BgTimerCb(void* arg)
{
    auto* self = static_cast<MyAudioMixer*>(arg);
    if (!self->bg_stopping_.load()) {
        self->ScheduleBgStep();
    }
}

void MyAudioMixer::StartBgTick()
{
    if (bg_stopping_.load() || bg_tick_running_ || bg_timer_ == nullptr) return;
    const esp_err_t err = esp_timer_start_periodic(bg_timer_, static_cast<uint64_t>(cfg_.bg_tick_ms) * 1000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_start_periodic failed: %s", esp_err_to_name(err));
        return;
    }
    bg_tick_running_ = true;
}

void MyAudioMixer::StopBgTick()
{
    if (!bg_tick_running_ || bg_timer_ == nullptr) return;
    esp_timer_stop(bg_timer_);
    bg_tick_running_ = false;
}
#endif  // CONFIG_MY_AUDIO_MIXER_DRIVER_BG
