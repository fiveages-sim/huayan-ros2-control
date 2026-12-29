# HY7 厂家 SDK 输入文件

本目录保存编译 `huayan_ros2_control` 所需的厂家 SDK 文件。文件来自授权获取的 HY7
厂家发布件；本包只负责按平台归档、校验来源，并在编译和安装时使用对应平台的库。

## 厂家发布件信息

| 项目 | 内容 |
| --- | --- |
| SDK 发布件 | HuayanRobotLibrary-C++ V1.0.18.0 |
| 头文件 | `samples/HR_Pro.h`，各平台共用 |
| 平台 | Linux x86_64、Windows x86_64（MSVC / MinGW） |
| 校验和 | 见本目录 `SHA256SUMS`，覆盖头文件和全部平台库文件 |

## 平台库一览

| 平台 | 工具链 | 目录 | 厂家文件 |
| --- | --- | --- | --- |
| Linux x86_64 | GCC/Clang | `lib/Linux/x86_64/` | `libHR_Pro.so` |
| Windows x86_64 | MSVC | `lib/Windows/x86_64/MSVC/` | Release：`HR_Pro.dll`、`HR_Pro.lib`；Debug：`HR_Prod.dll`、`HR_Prod.lib` |
| Windows x86_64 | MinGW | `lib/Windows/x86_64/MinGW/` | Release：`libHR_Pro.dll`、`libHR_Pro.dll.a`；Debug：`libHR_Prod.dll`、`libHR_Prod.dll.a`；运行依赖 `pthreadVC2.dll` |

厂家 V1.0.18.0 示例包中**没有**提供 Linux aarch64、macOS 或 Windows arm64 的库。

当前 `huayan_ros2_control` 插件只支持 **Linux x86_64**，编译时使用
`lib/Linux/x86_64/libHR_Pro.so`。Windows 库按平台保存在本目录中以便保留完整发布件，
但当前插件源码使用 POSIX 文件锁和 `$ORIGIN` 运行路径，不会使用这些 Windows 库。

## 目录布局

```text
external/
├── README.md
├── SHA256SUMS
└── hy7_cpp_examples/
    ├── samples/HR_Pro.h
    └── lib/
        ├── Linux/
        │   └── x86_64/libHR_Pro.so
        └── Windows/
            └── x86_64/
                ├── MSVC/
                │   ├── HR_Pro.dll
                │   ├── HR_Pro.lib
                │   ├── HR_Prod.dll
                │   └── HR_Prod.lib
                └── MinGW/
                    ├── libHR_Pro.dll
                    ├── libHR_Pro.dll.a
                    ├── libHR_Prod.dll
                    ├── libHR_Prod.dll.a
                    └── pthreadVC2.dll
```

## 放置或更新 SDK

从授权渠道获取厂家发布件并解压到 ROS 工作空间之外的目录，例如
`/opt/huayan/hy7_cpp_examples`。在 `huayan-ros2-control` 包根目录执行：

```bash
export SDK=/path/to/extracted/hy7_cpp_examples

# 编译必需的 Linux x86_64 文件
install -Dm644 "${SDK:?请设置 SDK 为解压后的厂家目录}/samples/HR_Pro.h" \
  external/hy7_cpp_examples/samples/HR_Pro.h
install -Dm644 "$SDK/lib/libHR_Pro.so" \
  external/hy7_cpp_examples/lib/Linux/x86_64/libHR_Pro.so

# Windows x86_64 库（参考归档，当前插件不加载）
install -d external/hy7_cpp_examples/lib/Windows/x86_64/MSVC \
  external/hy7_cpp_examples/lib/Windows/x86_64/MinGW
install -m644 "$SDK/lib/HR_Pro.dll" "$SDK/lib/HR_Pro.lib" \
  "$SDK/lib/HR_Prod.dll" "$SDK/lib/HR_Prod.lib" \
  external/hy7_cpp_examples/lib/Windows/x86_64/MSVC/
install -m644 "$SDK/lib/libHR_Pro.dll" "$SDK/lib/libHR_Pro.dll.a" \
  "$SDK/lib/libHR_Prod.dll" "$SDK/lib/libHR_Prod.dll.a" \
  "$SDK/lib/pthreadVC2.dll" \
  external/hy7_cpp_examples/lib/Windows/x86_64/MinGW/

(cd external/hy7_cpp_examples && sha256sum -c ../SHA256SUMS)
```

`SHA256SUMS` 对应当前测试过的 V1.0.18.0 发布件。校验和不一致时先确认 SDK 版本、平台和
文件是否完整，再重新放置；不要把不同发布件的头文件和库混用。更新 SDK 时应同步更新头文件、
全部平台库、`SHA256SUMS` 和上面的版本表。

不要把完整的厂家示例工程解压到 ROS 工作空间里，避免示例工程的 CMake 目标被 colcon 发现；
这里只需要头文件和库文件。

## CMake 集成

包内默认的 `HUAYAN_SDK_ROOT` 是 `external/hy7_cpp_examples`。CMake 在 Linux x86_64 上优先
使用 `lib/Linux/x86_64/libHR_Pro.so`；如果 `HUAYAN_SDK_ROOT` 指向的是解压后的厂家原始目录
（库在扁平的 `lib/libHR_Pro.so`），CMake 也会兼容该布局。

使用其他位置的 SDK 编译：

```bash
colcon build --packages-select huayan_ros2_control \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DHUAYAN_SDK_ROOT=/path/to/extracted/hy7_cpp_examples
```

从其他 SDK 路径切回包内默认目录时，需要加 `--cmake-clean-cache` 重新配置。当前 CMake
只接受 Linux x86_64；其他系统或架构会在配置阶段给出明确的平台不支持错误。

## 部署与分发

- 插件会链接 `libHR_Pro.so`，安装时把当前平台的库安装到包的 `lib` 目录，并把运行时
  搜索路径设置为 `$ORIGIN`。部署请使用正常安装，不要依赖源码树路径。
- 保持 `libHR_Pro.so` 与插件库位于同一目录，运行时不需要额外设置 `LD_LIBRARY_PATH`。
- 分享二进制或安装目录前先确认厂家再分发条款。
- 本包 `package.xml` 声明专有许可证；厂家 SDK 文件仍受厂家自身条款约束。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| CMake 报 `HY7 SDK header/library missing` | 按上面的命令放置 SDK 文件，或使用 `-DHUAYAN_SDK_ROOT` 指定目录。 |
| 插件加载时报找不到 `libHR_Pro.so` | 使用正常安装，确认库与插件位于同一目录，并检查 `$ORIGIN` 运行路径。 |
| `sha256sum -c` 校验失败 | 核对 SDK 发布版本、平台和文件完整性，确认后重新放置同一发布件。 |
| 修改 SDK 路径后仍使用旧库 | 加 `--cmake-clean-cache` 重新配置并编译。 |
