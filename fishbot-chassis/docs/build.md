# 可复验构建

Linux x86-64 或 WSL2 Ubuntu，建议在 Linux 文件系统的独立检出中运行。需要 Git、Python 3.12、Ninja、CMake 3.22 或更新版本、GCC/G++、Clang、libslirp0、libsdl2-2.0-0、libpixman-1-0、libgcrypt20 和 ESP-IDF 官方列出的主机工具。已验证的版本组合见每次导出的 build-manifest.json。若系统默认 Python 不同，先让 python3 指向带 venv 与 pip 的 3.12 解释器。本文命令均从 fishbot-chassis 开始。

## 主机

~~~bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python tools/check.py
cmake -S tests/host -B build-host -G Ninja -DFB_SANITIZE=ON
cmake --build build-host
ctest --test-dir build-host --no-tests=error --output-on-failure --output-junit results.xml
CC=clang CXX=clang++ cmake -S tests/host -B build-clang -G Ninja
cmake --build build-clang
ctest --test-dir build-clang --no-tests=error --output-on-failure --output-junit results.xml
deactivate
~~~

默认开启 ASan、UBSan 和警告即错误，测试强制保留断言。可使用 ctest -L host、-L mock、-L sil 分层诊断。gersemi 对未知 IDF 扩展命令会提示并保留原文，实际参数和依赖图由原生构建及工件检查确认。格式差异须修复，不能靠更新摘要消除。

## 官方 SDK 与固件

[官方版本](https://github.com/espressif/esp-idf/releases/tag/v6.1.1) 固定在 051e4c4eb20346e043cdd47bc388fde75ff8af63。选择一个空 SDK 目录。运行安装脚本前核对 Git 身份。

~~~bash
sdk="$HOME/esp/esp-idf-v6.1.1"
git clone --branch v6.1.1 --depth 1 --shallow-submodules --recursive -j4 https://github.com/espressif/esp-idf.git "$sdk"
test "$(git -C "$sdk" rev-parse HEAD)" = 051e4c4eb20346e043cdd47bc388fde75ff8af63
"$sdk/install.sh" esp32s3
python3 "$sdk/tools/idf_tools.py" install qemu-xtensa
. "$sdk/export.sh"
python -m pip install -r tools/idf-python.lock
python tools/sdk.py
idf.py set-target esp32s3
idf.py build
idf.py size
python tests/target/negative.py --build build
python tools/qualify.py --build build --inspect
python tools/qemu.py --build build --log build/qemu.log
~~~

[Python 版本锁](../tools/idf-python.lock)、源标签、28 个递归子模块、工具索引及通用和 S3 交叉编译器由 [sdk.py](../tools/sdk.py) 复核。QEMU 启动前另核对模拟器版本，运行后将日志中的源码和配置身份与生成文件比对。软件目标使用最小闭包，禁止网络组件和仿真单元进入产品。C99 是领域源码约束，SDK 组件使用其要求的 C 模式。分区表偏移 0x8000，NVS 0x9000，唯一 factory App 位于 0x10000，容量 2 MiB。没有无线组件，不分配专用 PHY 数据分区。应用预算 1.5 MiB，Flash 4 MiB。

- 日常增量只执行 idf.py build。首次选择目标会重新建立构建配置。不要把带有旧 sdkconfig 的复用目录当作干净环境。
- 离线构建在已准备完整 SDK、工具和 Python 环境后进行，不在线解析产品组件。缺依赖时先检查 IDF_PATH、IDF_TOOLS_PATH、Python 解释器、Git 标签和子模块状态。恢复后重新执行 sdk.py。不要改用移动分支。
- 正式复建使用两套干净检出及独立输出。可复用已校验的工具下载包。SDK 安装仍按 tools.json 验证，编译和链接从空目录开始。失败时留存阶段、完整对象身份、命令、退出码及脱敏日志。不要将凭据写入仓库或日志。
- 导出前确认 git status --porcelain 为空，并在当前检出中完成原生构建。将试验检查的 --inspect 换成 --out 指向仓外不存在的目录。示例为 python tools/qualify.py --build build --out "$HOME/fishbot-$(git rev-parse HEAD)"。核验可在该目录执行 sha256sum -c SHA256SUMS。导出成功只证明本次构建通过工件检查。

GitHub Actions 的 [工作流](../../.github/workflows/chassis-ci.yml) 并行运行静态、双编译器 Host 与真实构建。Required Gate 要求前置作业全部成功。上传摘要及验证日志，不发布固件。该工作流没有任何设备操作。
