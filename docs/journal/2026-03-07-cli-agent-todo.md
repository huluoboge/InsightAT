> 历史开发记录，原文来自 `docs/archive/2026-09-28/dev-notes/todo-list.md`。
> 下文是当时原文，不描述当前系统。现状以 [`docs/design/`](../design/README.md) 为准。

- [ ] 1 整个CLI tools适配agent应该有几项工作：
    - 1.1 cli命令自动可以自动返回agent能够识别的json格式的接口
    - 1.2 整个json应该有schema规范
    - 1.3 应该提供dry-run方式， 从而让agent能去调试
    - 1.4 成功返回0， 非0 为失败，错误代码有强制约定，从而让agent方便调试
    - 1.5 调用方式， CLI应该提供基于json文件作为参数的输入。 
    - 1.6 日志全部走cerr，cout走交互，从而支持agent通过io拿到交互数据。 
