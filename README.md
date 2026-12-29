# SwarmCycle 硬件历史方案

[当前整车与训练模型](https://github.com/crzzo0129/SwarmCycle/tree/main) · [历史目录](archive/README.md) · [下载本分支](https://github.com/crzzo0129/SwarmCycle/archive/refs/heads/hardware-history.zip) · [文件校验表](SHA256SUMS.txt)

这里按原目录保存历史模型、设计验证、旧版板卡和历次交付包。查看现行硬件或准备加工时，请先回到主分支。

- [历史 CAD 和试装记录](archive/hardware/)包含曾用于参数化重建的原始输入。下载后可在本地打开 `archive/index.html` 按主题查找。
- [交付记录](archive/outputs/)保留当时的压缩包和去重记录。[历史报告](archive/docs/)中的尺寸以当时方案为准。
- [旧版 MAG4](hardware/electronics/mag4/)包含初版、Rev C、Rev D 和早期 Rev E 的 KiCad 文件。旧 KiCad 压缩包使用 ICM-42688-P，现行电路板的 ICM-42605 工程请查看 [主分支 Rev E](https://github.com/crzzo0129/SwarmCycle/tree/main/hardware/electronics/mag4/rev-e)。整车采用 [Rev B](https://github.com/crzzo0129/SwarmCycle/tree/main/hardware/electronics/mag4/rev-b) 的安装几何。

需要重新生成依赖早期输入的装配时，将本分支的 `archive/` 放到主工程根目录，与 `hardware/` 并列。保留现行硬件目录中的板卡工程。历史文件中的相对链接按当时工程目录解析，部分早期路径和说明已失效。校验表按原始字节记录，共 881 项。
