# my-audio-mixer

**MIMO 音频混音矩阵（N 路输入 × M 路输出）**：把多路**已归一化 PCM**按增益矩阵
`G[in][out]` 加权求和，经统一帧时钟写到多路 `AudioSink`。让路 / ducking 用
「增益矩阵 + 淡变」表达，不另建策略机。

```text
输入 0 ────┐                      ┌── 输出 0（AudioSink*）
输入 1 ────┤    ┌─────────────┐   ├── 输出 1（AudioSink*）
  ...      ├──▶│  G[in][out] │──▶ │
输入 N-1 ──┘    │ 统一帧时钟   │   └── 输出 M-1（AudioSink*）
                └─────────────┘

out[j][n] = Σ_i ( in[i][n] × G[i][j] ) × output_gain[j] × master_gain
```

## 定位与边界

| 做 | 不做 |
|---|---|
| N×M 增益矩阵、统一帧时钟逐帧相加、软/硬限幅 | 不解码、不重采样：输入须是格式一致的 PCM（由 `my-audio-player` 的 `output_format` 保证） |
| 每路输入一个 `AudioSink` 适配器，可直接挂 `my-audio-player` / `MyPlayer` | 不碰 I2S 硬件 / DMA：输出是若干 `AudioSink*`（`I2sSink` 或板级 codec 适配） |
| 增益淡变（`RampGain`）表达 ducking / 切轨，避免咔哒 | 不内置业务策略（哪几路出声、AI 让路时机由上层调 `SetGain`/`RampGain`） |
| 欠载补静音 + 限幅/欠载计数诊断 | 不建网络/TLS，不读数据源 |
| `Step()` 无 RTOS 依赖，可脱离硬件单测 | 支持 8/16/24/32-bit PCM；各输出须与统一格式一致，不做逐输出重采样 |

与 `my-audio-player` / `my-player` 的关系：两者产出「格式归一化 PCM」，本组件接收这些 PCM做路由与相加；`my-audio-mixer` 是 `AudioSink` 之上的输出复用/混音层。

## 使用指南

```cpp
#include "my_audio_mixer.h"

MyAudioMixer::Config cfg;
cfg.format = {.sample_rate = 44100, .bits_per_sample = 16, .channels = 2};
MyAudioMixer mixer;
mixer.Init(cfg);

mixer.AddInput(0);                 // TTS 轨（直接推 PCM）
mixer.AddInput(1);                 // 音乐轨（挂 my-audio-player）
mixer.AddOutput(0, &codec_sink);   // 唯一扬声器输出

mixer.SetGain(0, 0, 1.0f);         // TTS -> Speaker
mixer.SetGain(1, 0, 0.8f);         // 音乐 -> Speaker
mixer.Start();

mixer.WriteInput(0, tts_pcm, tts_bytes);   // TTS 直接推
// 音乐轨：player_cfg.sink = mixer.InputSink(1);

// AI 说话时把音乐压低（ducking），淡入 50 ms
mixer.RampGain(1, 0, 0.2f, 50);
mixer.RampGain(1, 0, 0.8f, 200);

mixer.Stop();
```

## 两种驱动方式（编译期二选一）

由 Kconfig `choice MY_AUDIO_MIXER_DRIVER` 决定，**未选中的驱动实现、实例成员与依赖
完全不进编译**（链接期也不引入），以减小固件体积与每个实例的内存：

- `Driver::kTask`（`CONFIG_MY_AUDIO_MIXER_DRIVER_TASK`，默认）：组件自建独立 FreeRTOS
  混音任务，按 `pump_frames / sample_rate` 的帧时钟调用 `Step()`；节拍稳定，写输出
  sink 阻塞等 DMA 时不与其它后台任务争用执行线程。
- `Driver::kBackground`（`CONFIG_MY_AUDIO_MIXER_DRIVER_BG`）：不建任务，由 `esp_timer`
  周期节拍把「推进一拍 `Step()`」调度到 `my-background` 共享后台线程。省下一份任务栈，
  代价见下方警示。`Config::driver` 须与此处选择一致，否则 `Init()` 返回
  `ESP_ERR_NOT_SUPPORTED`。

> **bg 模式是重载，不是轻任务**：`Step()` 输出的 `AudioSink::Write()` 最终会
> `i2s_channel_write(..., portMAX_DELAY)` 阻塞等 DMA，每拍约 5 ms 持续占住共享后台线程，
> 会饿死排在后面的 HTTP 等其它后台任务。仅在确认后台没有实时敏感任务时选用，音频优先
> 用默认的独立任务（或宿主的高优先级专用节拍自行周期性调用 `Step()`）。

bg 驱动内部用 `esp_timer`（`ESP_TIMER_TASK`）按 `bg_tick_ms` 周期投递一个 `BgStepTask`
到 `my-background`，跑完即析构、不重排（避免忙轮询），以去重计数保证队列里最多一个
未开跑的 step；`Stop()` / 析构先禁投递、停定时器、等在途 step 走完，再关闭 sink / 删除定时器。

## 配置项（Kconfig，`MyAudioMixer 组件配置`）

| 项 | 默认 | 说明 |
|---|:-:|---|
| `CONFIG_MY_AUDIO_MIXER_MAX_INPUTS` | 4 | 最大输入轨数 N（1–8） |
| `CONFIG_MY_AUDIO_MIXER_MAX_OUTPUTS` | 2 | 最大输出轨数 M（1–8）；M=1 即 N×1 |
| `CONFIG_MY_AUDIO_MIXER_INPUT_RING_FRAMES` | 512 | 每输入轨环形缓冲帧数，写满则部分写入传背压 |
| `CONFIG_MY_AUDIO_MIXER_PUMP_FRAMES` | 240 | 每拍混音帧数（44.1kHz 约 5.4 ms） |
| `CONFIG_MY_AUDIO_MIXER_DRIVER` | `..._TASK` | choice 二选一：`..._TASK` / `..._BG`（仅选中者进编译） |
| `CONFIG_MY_AUDIO_MIXER_BG_TICK_MS` | 5 | 仅 `..._BG`：投递一拍的周期节拍（ms） |
| `CONFIG_MY_AUDIO_MIXER_TASK_STACK` / `_PRIORITY` / `_CORE` | 4096 / 4 / -1 | 仅 `..._TASK`：内部驱动任务参数 |

## 内存布局（对齐与填充）

32 位 RISC-V 上对齐粒度为 4 字节。成员若按「4 字节 / 1 字节交错」声明，编译器会在
1 字节成员后插入填充（padding）以对齐下一个 4 字节成员。本组件把 **4 字节对齐成员
集中在前、1 字节标量集中在末尾**，消除内部填充：

| 结构 | 大小 | 说明 |
|---|:-:|---|
| `Config` | **40 B** | 4 字节字段在前（含 `bg_tick_ms`），`max_inputs`/`max_outputs`/`task_core`/`soft_clip`/`driver` 集中块尾 |
| `MyAudioMixer`（`DRIVER_TASK=y`） | **256 B** | 含 `task_`、`task_exit_`，无 bg 成员 |
| `MyAudioMixer`（`DRIVER_BG=y`） | **272 B** | 含 `bg_mutex_`/`bg_queued_gen_`/`bg_inflight_`/`bg_gen_`/`bg_timer_`/`bg_stopping_`/`bg_tick_running_`，无 `task_` |

`GainCell`（20 B）、`Stats`（12 B）本身全为 4 字节成员，无填充。两种驱动互斥编译，
各自只带入自己那一份成员。源码头文件与 `.cc`
已按「数据流 / 线程模型 / 核心算法」补了教学性注释，建议按 `.cc` 文件头的阅读顺序看。

### 每拍的临时内存（Step）

`Step()` 用**读取 / 消费分离**（`InputTrack::Peek` / `Consume`）取代 `in_buf` 拷贝：
`Peek` 返回指向 ring 内部的 1~2 段只读视图（栈上 `views[kMaxInputs]`），M 路输出都从
同一份视图取样本，算完后 `Consume` 一次推进读指针。因此**输入侧零拷贝、零 per-step 堆分配**，
也不再有 `in_buf` 那份 `max_inputs × pump_frames × ch × 2` 字节的临时缓冲。
（输出侧 `out_buf` 仍每拍分配，留待后续提成成员复用。）

### 位深约定

支持 8 / 16 / 24 / 32 bit（与 `my-audio-player` 的 `AudioResampler` 一致）：8-bit 为无符号
偏移（128 为静音），16/24/32-bit 为有符号小端补码，24-bit 为 packed 3 字节。求和与淡变统一在
归一化 `float ∈ [-1, 1]` 域进行，满量程换算收敛在 `LoadNormalized` / `StoreNormalized` 两端；
`Store` 用与 `Load` 相同的满量程因子 `F = 2^(bits-1)`，保证 round-trip 误差 ≤ 1 LSB。

## 依赖

```yaml
dependencies:
  idf: ">=5.4"
  smallin/my-audio-player: ">=0.6.0"   # AudioSink / PcmFormat
  smallin/my-background: ">=2.1.2"     # 仅 Driver::kBackground 编译期需要
```

## 状态

接口骨架（0.1.0）：API、拓扑管理、增益矩阵与淡变、8/16/24/32-bit 混音步进、
独立任务 / my-background 编译期二选一驱动已成形；按输出的独立重采样、淡变曲线优化、
`out_buf` 成员化复用等待补全。
