# MILLI 置顶进度组件

Windows 10/11 上的可选 WPF 工具。独立于 Windows 和 Linux 的仿真进程，在本机显示当前迭代、已完成项、比例和本地更新时间。每个清单项等权。百分比只表示清单完成比例。

## 构建和打开

使用 Windows PowerShell 和 .NET Framework 4.x，在本目录执行下列命令。

```powershell
& .\source\build.ps1
& .\source\bin\MILLI-Progress.exe
```

## 每次迭代更新

每次完成工作、切换当前工作或发现阻塞时调用一次。已完成项数量没有变化时可以省略 `-Done`。示例对应随附的四项安装清单。

```powershell
& .\source\bin\Set-MilliProgress.ps1 -Done 1 -Current '安装依赖' -Note '源码已下载。正在准备 Python 环境。'
& .\source\bin\Set-MilliProgress.ps1 -Current '安装视觉依赖' -Note '物理环境已就绪，正在安装渲染器。'
```

若需换一轮清单，传入 `-Iteration`、`-Steps` 和 `-Done 0`。同一轮返工可指定 `-Reopen`。小窗监听同目录下的 `status.json`，文件变更立即刷新，每秒再检查一次。更新脚本采用原子替换，保留上一版及 `iterations.jsonl` 逐条历史。不同电脑间要由项目执行方传入进度。组件不会连接服务器、猜测完成比例或跟踪未经接入的进程。

拖动标题移动窗口，点击进度明细展开清单，可折成单行。右上角关闭小窗不会影响仿真。交付总览优先打开本地 HTML，缺少该文件时打开项目仓库。
