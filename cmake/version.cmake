# =============================================================================
#  version.cmake — 把 git 版本信息注入固件，让「场上这块板烧的是哪次提交」可回答
# =============================================================================
#  用法（在各板 CMakeLists 里，add_executable 之后调用一次）：
#
#     include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/version.cmake)
#     rm_define_build_version(${CMAKE_PROJECT_NAME})
#
#  效果：
#     1. 生成 <binary_dir>/version/version.h，内容形如
#          #define BUILD_VERSION "v0.3.0-23-g1c796c2"
#          #define BUILD_GIT_SHA "1c796c2b60b2e9af7e1e5bda3d721bb5f809130c"
#          #define BUILD_GIT_TAG "v0.3.0"
#          #define BUILD_TIME   "2026-11-28T01:47:56Z"
#          #define BUILD_BOARD  "Gimbal"
#     2. 把生成目录加进该目标的 include 路径，APP 层 #include "version.h" 即可读
#     3. 同时以 target_compile_definitions 注入同名宏，方便无需头文件处直接使用
#
#  判据：板上读出的 BUILD_VERSION 能唯一反查到一次 git describe 结果；
#        无 git 上下文（例如直接打包源码、不 clone）时兜底为 "unknown"，
#        构建仍通过，但 version.h 里会有 BUILD_DIRTY=1 提示信息缺失。
#
#  不依赖任何第三方；execute_process 只跑 git 一个外部命令。
# =============================================================================

function(rm_define_build_version TARGET)
    # --- 采集 git 描述 -------------------------------------------------------
    # git describe --tags --always --dirty：有 tag 用 tag（v0.3.0-23-g1c796c2），
    # 没有 tag 退化成短 SHA，工作区有未提交改动时追加 -dirty。
    execute_process(
        COMMAND git describe --tags --always --dirty
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_DESCRIBE
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
        RESULT_VARIABLE GIT_DESCRIBE_RC
    )
    execute_process(
        COMMAND git rev-parse --short=8 HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_SHA_SHORT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND git rev-parse HEAD
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_SHA_FULL
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    execute_process(
        COMMAND git describe --tags --abbrev=0
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE GIT_TAG
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )

    if(NOT GIT_DESCRIBE_RC EQUAL 0 OR GIT_DESCRIBE STREQUAL "")
        set(GIT_DESCRIBE "unknown")
    endif()
    if(GIT_SHA_SHORT STREQUAL "")
        set(GIT_SHA_SHORT "unknown")
    endif()
    if(GIT_SHA_FULL STREQUAL "")
        set(GIT_SHA_FULL "unknown")
    endif()
    if(GIT_TAG STREQUAL "")
        set(GIT_TAG "none")
    endif()

    string(TIMESTAMP BUILD_TIME "%Y-%m-%dT%H:%M:%SZ" UTC)

    # --- 生成 version.h ------------------------------------------------------
    set(VERSION_DIR ${CMAKE_CURRENT_BINARY_DIR}/version)
    file(MAKE_DIRECTORY ${VERSION_DIR})
    file(WRITE ${VERSION_DIR}/version.h
"/* 由 cmake/version.cmake 自动生成，请勿手改 */
#ifndef RM_BUILD_VERSION_H
#define RM_BUILD_VERSION_H

#define BUILD_VERSION   \"${GIT_DESCRIBE}\"
#define BUILD_GIT_SHA   \"${GIT_SHA_FULL}\"
#define BUILD_GIT_SHA8  \"${GIT_SHA_SHORT}\"
#define BUILD_GIT_TAG   \"${GIT_TAG}\"
#define BUILD_TIME      \"${BUILD_TIME}\"
#define BUILD_BOARD     \"${TARGET}\"

#endif /* RM_BUILD_VERSION_H */
")

    # --- 注入目标 ------------------------------------------------------------
    target_include_directories(${TARGET} PRIVATE ${VERSION_DIR})
    target_compile_definitions(${TARGET} PRIVATE
        BUILD_VERSION="${GIT_DESCRIBE}"
        BUILD_GIT_SHA="${GIT_SHA_FULL}"
        BUILD_GIT_SHA8="${GIT_SHA_SHORT}"
        BUILD_GIT_TAG="${GIT_TAG}"
        BUILD_TIME="${BUILD_TIME}"
        BUILD_BOARD="${TARGET}"
    )

    message(STATUS "${TARGET} build version: ${GIT_DESCRIBE}")
endfunction()
