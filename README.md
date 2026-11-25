# Transport-Car

工创赛搬运车项目。目前可以下载和编译底盘代码。

1. **进仓库**：用自己的 GitHub 账号登录，接受子明发来的协作者邀请。
2. **拿代码**：打开 [chassis 分支](https://github.com/XCiscoding/Transport-Car/tree/chassis)，点绿色 **Code → Download ZIP**，下载后解压。
3. **编译**：用 STM32CubeIDE 1.19.0，选 **File → Import → General → Existing Projects into Workspace**。选解压后的文件夹，导入 `PBRoBot`，选择 `Debug` 后点 **Build Project**。

用 Git 也可以直接拉底盘代码：

```sh
git clone --branch chassis --single-branch https://github.com/XCiscoding/Transport-Car.git
```

想改底盘参数、看代码入口或跑测试，打开 [底盘说明](https://github.com/XCiscoding/Transport-Car/blob/chassis/README.md)。拿到代码后先编译，实车首测前要核对新车的按键和轮径。
