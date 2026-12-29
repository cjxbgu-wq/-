cmake_minimum_required(VERSION 3.22.1)
project("vcam15")

add_library(vcam SHARED
    src/main/cpp/jni/vcam_jni.cpp
)
target_include_directories(vcam PRIVATE src/main/cpp)
target_link_libraries(vcam log android)

add_library(vcam_hook SHARED
    src/main/cpp/hook/camera_hook.cpp
)
target_include_directories(vcam_hook PRIVATE src/main/cpp)
target_compile_options(vcam_hook PRIVATE -fvisibility=hidden -O2 -fno-exceptions -fno-rtti)
target_link_libraries(vcam_hook log dl android)

# 保持 add_executable，NDK 提供 _start 和 bionic 初始化
add_executable(vcam_injector
    src/main/cpp/injector/injector.cpp
)
target_include_directories(vcam_injector PRIVATE src/main/cpp)
target_link_libraries(vcam_injector log dl)

# 复制为 libvcam_injector.so 到 jniLibs，随 APK 打包
add_custom_command(TARGET vcam_injector POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory
        ${CMAKE_CURRENT_SOURCE_DIR}/src/main/jniLibs/arm64-v8a
    COMMAND ${CMAKE_COMMAND} -E copy
        $<TARGET_FILE:vcam_injector>
        ${CMAKE_CURRENT_SOURCE_DIR}/src/main/jniLibs/arm64-v8a/libvcam_injector.so
    COMMENT "Copying vcam_injector to jniLibs/arm64-v8a/libvcam_injector.so"
)
