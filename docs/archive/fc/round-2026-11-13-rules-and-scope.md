> Historical record. Superseded; not a current source.

# Round 2026-11-13 — Rules and Scope

- Status: active
- Source: user instruction, 2026-11-13
- Applies to: all work in this round
- Project rules: `docs/fc/engineering-rules.md` remains mandatory

## 1. Rules

1. 没有时间限制，可以持续推进。
2. 没有 Token 消耗限制，可以多消耗 Token 与发起子代理作推理及生成推进任务的必要文档。
3. 本轮的编排者可以先作调研及计划拆分，争取并行推进提高效率。
4. 严格遵守项目约定，不作自行发明。
5. 阶段性推进每次都要提交。
6. 硬件环境在线，可以自行烧录、配置与检查。
7. 调试、观察及分析固件运行状态时，争取多使用 OpenOCD 联机分析。

## 2. Scope

1. 完成失效保护的完整链条及相关必须的移植补全。
2. 读取原定的 I2C 通讯优化指导方案并实施，目标是稳定及提升任务效率。
3. 完成第 1、2 项后，对项目情况作复审，补全几大模块的核心移植缺失，包括导航模块、闭环控制模块、逻辑编程模块。

## 3. Execution Order

- Stage 1: failsafe complete chain and required ports.
- Stage 2: I2C scheduling and error-handling improvements.
- Stage 3: project review, then navigation / closed-loop control / logic-programming core port gaps.

Each stage is committed separately. No push.
