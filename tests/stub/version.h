/* version.h 的测试替身：host 测试没有 CMake 生成目录，这里给固定值。
 * 真机构建时由 cmake/version.cmake 在 <binary_dir>/version/ 生成真头，
 * include 路径优先级更高，会覆盖本替身。
 * 固定用 "v0.1.1-3-gdc93531"：三段版本 0/1/1、SHA8 前 4 字节 "dc93"、干净构建。 */
#ifndef RM_BUILD_VERSION_H
#define RM_BUILD_VERSION_H

#define BUILD_VERSION   "v0.1.1-3-gdc93531"
#define BUILD_GIT_SHA   "dc93531b60b2e9af7e1e5bda3d721bb5f809130c"
#define BUILD_GIT_SHA8  "dc93531b"
#define BUILD_GIT_TAG   "v0.1.1"
#define BUILD_TIME      "2026-11-28T00:00:00Z"
#define BUILD_BOARD     "Gimbal"

#endif /* RM_BUILD_VERSION_H */
