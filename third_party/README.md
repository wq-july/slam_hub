# 第三方依赖

## 离线源码

Rerun C++ SDK 固定为 **0.43.2**，源码、各平台预编译 C 静态库和许可证保存在 `rerun_cpp_sdk/`。
其最小 Arrow 构建需要的三个源码包也随项目保存，不再依赖构建机联网：

| 依赖 | 版本 | 位置 |
|---|---|---|
| Apache Arrow | 18.0.0 | `archives/apache-arrow-18.0.0.tar.gz` |
| xsimd | 13.0.0 | `archives/xsimd-13.0.0.tar.gz` |
| mimalloc | 2.0.6 | `archives/mimalloc-v2.0.6.tar.gz` |

`archives/manifest.cmake` 记录并检查 SHA256。缺少源码包或校验失败时立即报错，不回退到网络下载。
压缩包内保留原始许可证和 NOTICE，版本、来源及校验和见 [archives/README.md](archives/README.md)。
这些源码包应与项目一起保存；`.cache/downloads` 已不参与正常构建。

Rerun 原始发行包来源：
https://github.com/rerun-io/rerun/releases/download/0.43.2/rerun_cpp_sdk.zip

原始 ZIP SHA256：`e2d5090469f6724eacb2030c1e45191373418bedbaa5fe8e93fd83bae1d4fe91`。
SDK 许可证位于目录内的 `LICENSE-MIT`、`LICENSE-APACHE` 和 `THIRD_PARTY_NOTICES.md`。

## 构建和缓存

`rerun_build/` 是独立 CMake 入口，仅编译 SDK 和最小 Arrow，并启用 Rerun Unity Build。
主项目通过 `ExternalProject` 调用它，再导入静态库；不会把第三方翻译单元挂到主项目的编译规则里。
第三方优先固定使用 Ninja，与主项目选择 Makefiles 或 Ninja 无关。

首次离线构建仍需编译源码，之后复用 `.cache/dependencies/rerun-<工具链配置指纹>/build/`。
清理应用 `build/`、修改 SDK 业务代码，或切换主项目生成器不会清除第三方的 CMake 缓存、Ninja 依赖数据库和对象文件。
每次构建会进行一次很短的第三方增量检查，SDK 自身源码改变时仍能正确重编。
更换编译器、架构、构建模式或已记录的编译选项会使用不同缓存，避免混用不兼容产物。

通过 `-DMSFSLAM_DEPENDENCY_CACHE=/path/to/cache` 可迁移缓存位置。
`-DMSFSLAM_WITH_RERUN=OFF` 可完全跳过可视化及其第三方依赖。
项目可视化封装仍位于 `src/sdk/modules/system/visualizer/`。

对上游 `download_and_build_arrow.cmake` 保留少量集成补丁：支持本地 Arrow URL、
`RERUN_ARROW_EXTRA_CMAKE_ARGS` 离线初始化缓存，以及安全的补丁应用边界。
`rerun_build/arrow-offline.cmake.in` 在 Arrow 自己的配置进程中指定 xsimd/mimalloc 的本地路径，
生成的依赖下载步骤只执行本地校验和解包。
