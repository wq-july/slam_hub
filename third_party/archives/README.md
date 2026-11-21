# 固定版本源码包

正常构建不下载这些文件；直接使用本目录中的原始压缩包。
`manifest.cmake` 在配置阶段逐一检查 SHA256；Arrow 也会按上游固定校验和再次验证。

| 文件 | 来源 | SHA256 |
|---|---|---|
| apache-arrow-18.0.0.tar.gz | https://github.com/apache/arrow/releases/download/apache-arrow-18.0.0/apache-arrow-18.0.0.tar.gz | `abcf1934cd0cdddd33664e9f2d9a251d6c55239d1122ad0ed223b13a583c82a9` |
| xsimd-13.0.0.tar.gz | https://github.com/xtensor-stack/xsimd/archive/13.0.0.tar.gz | `8bdbbad0c3e7afa38d88d0d484d70a1671a1d8aefff03f4223ab2eb6a41110a3` |
| mimalloc-v2.0.6.tar.gz | https://github.com/microsoft/mimalloc/archive/v2.0.6.tar.gz | `9f05c94cc2b017ed13698834ac2a3567b6339a8bde27640df5a1581d49d05ce5` |

压缩包没有重新打包；原始许可证位于 Arrow 的 `LICENSE.txt`/`NOTICE.txt`、
xsimd 的 `LICENSE` 和 mimalloc 的 `LICENSE` 中。
