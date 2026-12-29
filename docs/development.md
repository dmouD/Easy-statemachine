# 构建与测试

[文档首页](index.md) · [核心概念](concepts.md) · [C++ 集成](core_api.md#普通-c-项目接入) · [Python 打包](python_api.md#维护和发布) · [ROS 2 构建](ros2_tutorial.md#构建与启动)

已有源码时从仓库根目录开始。只需构建自己要用的部分。Python 包、纯 C++ 应用、ROS 工作区和文档站各自有独立入口。

```sh
git clone https://github.com/dmouD/Easy-statemachine.git
cd Easy-statemachine
```

## C++ 核心

普通应用请先试 [C++ 教程](cpp_tutorial.md)。以下命令构建仓库的单元测试，需要安装 GTest。单独集成核心库时无需 GTest。

```sh
cmake -S easy_sm_core -B build/core-tests -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core-tests --config Release
cd build/core-tests
ctest -C Release --output-on-failure
cd ../..
```

测试包括基础类型、分层状态、抢占与队列、构建与导出。排查库路径和 Windows DLL 载入问题时，可参考[常见问题](core_api.md#常见问题)。

## Python 绑定

准备 CPython 3.10 或更新版本和对应的开发头文件，在有 C++14 编译器的虚拟环境里运行以下命令。

```sh
python -m pip install . pytest
python -m pytest -q easy_sm_python/tests
python easy_sm_python/examples/mission.py
```

测试会在空目录中运行 [Python 教程](python_tutorial.md) 的程序，并核对紧随其后的文本输出。修改示例时，请同步修改教程和 `easy_sm_python/examples/` 中对应的完整脚本。比较不同版本的耗时见[基准测试](python_api.md#本地性能对比)。

## ROS 2 工作区

需要 ROS 2 Jazzy、colcon 和初始化过的 rosdep。下列 Bash 命令构建四个 ROS 工作区包，包含需要 `nav2_msgs` 的巡检示例。只想运行 `sm_node` 时，使用[更小的构建范围](ros2_tutorial.md#构建与启动)。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths easy_sm_core easy_sm_msgs easy_sm_ros easy_sm_examples --ignore-src -y
colcon build --cmake-args -DCMAKE_CXX_FLAGS="-Wall -Wextra -Wpedantic -Werror"
source install/setup.bash
export ROS_DOMAIN_ID=84
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon test
colcon test-result --all --verbose
ros2 run easy_sm_examples patrol_self_check
```

`patrol_self_check` 会启动本地导航桩，成功完成六个阶段后退出。交互操作见[巡检演示](ros2_tutorial.md#模拟巡检)，端到端测试另见[测试套件说明](https://github.com/dmouD/Easy-statemachine/blob/main/tests_e2e/README.md)。

## 文档站

文档正文保存在 `docs/`，站点导航在 `mkdocs.yml`。用独立虚拟环境安装文档工具，应用运行时不依赖它们。以下命令从仓库根目录执行。

```sh
python -m pip install -r requirements-docs.txt
python -m mkdocs serve
```

打开终端显示的本地预览地址。保存 Markdown 后页面会刷新。在终端按 `Ctrl+C` 停止预览，再运行严格构建检查站内链接和标题锚点。

```sh
python -m mkdocs build --strict
```

生成目录为 `build/docs-site/`。目录由构建工具管理，请把源文件保留在 `docs/`。源码链接指向 GitHub，页面之间使用相对的 Markdown 路径，这样在仓库里也可以直接阅读。

### 自动发布到 GitHub Pages

把文档改动推送或合并到 `main` 后，[Documentation 工作流](https://github.com/dmouD/Easy-statemachine/actions/workflows/docs.yml) 会自动构建并发布[文档站](https://dmoud.github.io/Easy-statemachine/)。触发范围包括 `docs/` 下的文件、`mkdocs.yml`、`requirements-docs.txt` 和 `.github/workflows/docs.yml`。只修改根目录的 README 不会触发构建。

工作流会执行严格构建，确认首页和搜索索引均已生成且非空，再将 `build/docs-site/` 发布到 GitHub Pages。构建失败时，线上仍显示上次成功发布的内容。打开工作流中对应提交的 `build` 日志即可排查原因。

如需重新发布当前版本，在工作流页面点击 **Run workflow**，选择 `main` 后运行。文档发布与 PyPI 发版相互独立。
