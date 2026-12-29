# 两种驱动编译期二选一，未选中的驱动及其依赖完全不进构建：
# - Driver::kTask 只需要 freertos
# - Driver::kBackground 需要 esp_timer（周期节拍）+ my-background（共享后台线程）
set(REQUIRES
    "my-audio-player"   # AudioSink / PcmFormat
    "freertos"
)
set(PRIV_REQUIRES "")
if(CONFIG_MY_AUDIO_MIXER_DRIVER_BG)
    list(APPEND REQUIRES "esp_timer")
    list(APPEND PRIV_REQUIRES "my-background")
endif()

idf_component_register(
    SRCS
        "src/my_audio_mixer.cc"
    INCLUDE_DIRS
        "include"
    REQUIRES
        ${REQUIRES}
    PRIV_REQUIRES           #[[ 只在 .cc 中用到的组件 ]]
        ${PRIV_REQUIRES}
)
