# YLP-W00 mainline 7.4-rc7 KernelSU 补丁说明

## 基线与来源

- 内核基线：`10f7e035e25345c7ca900d1a2ba5612aafe89911`（`ASoC: qdsp6: topology: apply speaker gain dynamically while active`）。
- KernelSU 上游：<https://github.com/tiann/KernelSU>（用户文字里的 `kernelSU` 为大小写笔误，实际官方仓库为 `KernelSU`）。
- KernelSU 维护分支：`ylp-w00-mainline`，基线 `dc48a9d7b929957d5d0204390aaa1d4f6e37f8e6`（`v3.3.2-9-gdc48a9d7`，2026-12-21），`upstream` remote 指向官方仓库，分支跟踪 `upstream/main`；当前无相对上游内核源码的本地改动（仅增加本 `ylp-w00/` 补丁目录提交）。
- 维护远端：`origin` = <https://github.com/woshigenm/kernelsu>（私有仓库），推送分支 `ylp-w00-mainline`。
- KernelSU 完整 clone 位于 `../KernelSU/`，保留 `.git` 与完整提交历史（2776 commits，已 unshallow）。不要删除 `.git`，否则 Kbuild 会把 `KSU_VERSION` 退化为 16，管理器将拒绝（`MINIMAL_SUPPORTED_KERNEL=32513`）。
- 本序列仅需内置驱动集成补丁；当前 KernelSU main 通过 kprobe/kretprobe、syscall tracepoint、syscall table 动态 patching 和 LSM static call patching 完成 hook，不需要修改 `fs/exec.c`、`fs/open.c`、`fs/read_write.c`、`fs/stat.c` 等内核源码。

## 补丁顺序

1. `0001-drivers-integrate-kernelsu-builtin.patch`
   - `drivers/Kconfig`：`source "drivers/kernelsu/Kconfig"`
   - `drivers/Makefile`：`obj-$(CONFIG_KSU) += kernelsu/`
   - 新增符号链接 `drivers/kernelsu -> ../KernelSU/kernel`
   - SHA-256：`d928f404da8802c96b61636a57289599b828925e8e2b34204848407ddf91fd27`
2. `ksu.config`（配置片段，使用 `scripts/config` 逐项写入或 `merge_config.sh` 合并）
   - `CONFIG_KSU=y`
   - `CONFIG_KSU_DEBUG=n`、`CONFIG_KSU_DISABLE_MANAGER=n`、`CONFIG_KSU_DISABLE_POLICY=n`
   - `CONFIG_HEADERS_INSTALL=y`（内嵌 preinit runner，并把 UAPI 头导出到 `usr/include`）

## 目录与目标树要求

补丁里的符号链接目标为相对路径 `../KernelSU/kernel`，即要求内核源码树根目录下存在包含 `kernel/` 的 KernelSU 仓库（与上游 `kernel/setup.sh` 约定一致）。例如：

```sh
# 在内核源码树根目录（worktree 或独立副本）执行
git apply --check /flash/guangai-research-20261223/kernelsu-adapt-20261223/patches/0001-drivers-integrate-kernelsu-builtin.patch
git apply /flash/guangai-research-20261223/kernelsu-adapt-20261223/patches/0001-drivers-integrate-kernelsu-builtin.patch
ln -s /flash/guangai-research-20261223/kernelsu-adapt-20261223/KernelSU KernelSU
```

本实验目录中的 `worktree/KernelSU -> ../KernelSU` 即为此布局。不要把 `KernelSU/` 里的 `.git` 去掉或只拷 `kernel/` 而丢失 git 元数据。

## 配置与构建命令（离线验证用）

从当前 `kernel/out/.config` 复制配置到独立输出目录后启用 `ksu.config`：

```sh
scripts/config --file "$OUT/.config" --enable KSU --disable KSU_DEBUG --enable HEADERS_INSTALL
make O="$OUT" ARCH=arm64 LLVM=1 KERNELRELEASE=7.4.0-rc7-ge329cab7f188 olddefconfig
make O="$OUT" ARCH=arm64 LLVM=1 KERNELRELEASE=7.4.0-rc7-ge329cab7f188 -j12 Image
```

- `KERNELRELEASE=7.4.0-rc7-ge329cab7f188` 只是为了让本次离线编译产物与设备现有 40 个打包模块（audio 28 + WiFi/BT 12）的 vermagic 对齐以便门禁检验，不写入 `.config`。
- 若未来正式构建 `10f7e035e253` 默认 release（`7.4.0-rc7-g10f7e035e253`），必须二选一：按新 release 重建全部运行时模块；或显式保持 `KERNELRELEASE`/`CONFIG_LOCALVERSION` 对齐现有 `7.4.0-rc7-ge329cab7f188`（后者需评估新源码是否引入 ABI/模块不匹配，不可默认当作等价）。
- 基线 `.config` 已有 `CONFIG_KPROBES=y`、`CONFIG_KRETPROBES=y`、`CONFIG_EXT4_FS=y`、`CONFIG_KALLSYMS_ALL=y`、`CONFIG_TRACEPOINTS=y`、`CONFIG_HAVE_SYSCALL_TRACEPOINTS=y`、`CONFIG_SECURITY_SELINUX=y`、`CONFIG_DEBUG_INFO_BTF=y`、`CONFIG_NVMEM_SPMI_SDAM=y`。
- 使能 `CONFIG_HEADERS_INSTALL=y` 后 Kbuild 会执行 headers 生成 `usr/include` 并编译 14824 B 的静态 preinit runner（`drivers/kernelsu/preinit/runner.elf`）；未使能时 KernelSU 仍可编译，但会打印 `preinit disabled`，模块 preinit 功能不可用。

## 应用检查结果

在干净 `10f7e035e253` 索引/文件上 `git apply --check` 与 `git apply` 均成功；随后在独立 worktree 编译 `Image` 成功（详见上级目录报告）。
