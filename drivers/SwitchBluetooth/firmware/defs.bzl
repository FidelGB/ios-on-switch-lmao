"""Build the BCM4356A3 Cortex-M3 Bluetooth firmware island and its QEMU CPU test ELF."""

_TOOLCHAIN_ATTRS = {
    "_gcc": attr.label(
        default = "@arm_none_eabi//:bin/arm-none-eabi-gcc",
        executable = True,
        allow_single_file = True,
        cfg = "exec",
    ),
    "_objcopy": attr.label(
        default = "@arm_none_eabi//:bin/arm-none-eabi-objcopy",
        executable = True,
        allow_single_file = True,
        cfg = "exec",
    ),
    "_toolchain": attr.label(default = "@arm_none_eabi//:all"),
}

_COMMON_CFLAGS = [
    "-mcpu=cortex-m3",
    "-mthumb",
    "-mfloat-abi=soft",
    "-Os",
    "-std=c11",
    "-ffreestanding",
    "-fno-builtin",
    "-fno-tree-loop-distribute-patterns",
    "-fno-stack-protector",
    "-fno-unwind-tables",
    "-fno-asynchronous-unwind-tables",
    "-ffunction-sections",
    "-fdata-sections",
    "-nostdlib",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-Wconversion",
    "-Wsign-conversion",
]

def _link(ctx, elf, flags, srcs, inputs):
    args = ctx.actions.args()
    args.add_all(flags)
    args.add_all(srcs)
    args.add("-o", elf)
    ctx.actions.run(
        executable = ctx.executable._gcc,
        arguments = [args],
        inputs = inputs,
        tools = ctx.files._toolchain,
        outputs = [elf],
        mnemonic = "BtM3Link",
        env = {"PATH": "/usr/bin:/bin"},
    )

def _payload_impl(ctx):
    elf = ctx.actions.declare_file(ctx.label.name + ".elf")
    flags = _COMMON_CFLAGS + [
        "-flto",
        "-flto-partition=one",
        "-Wl,--build-id=none,--gc-sections,--fatal-warnings,--no-warn-rwx-segments",
        "-Wl,--undefined=switch_bt_early_init",
        "-Wl,--undefined=switch_bt_fw_config",
        "-T",
        ctx.file.link_script.path,
    ]
    _link(ctx, elf, flags, ctx.files.srcs, ctx.files.srcs + ctx.files.hdrs + [ctx.file.link_script])

    binary = ctx.actions.declare_file(ctx.label.name + ".bin")
    ctx.actions.run(
        executable = ctx.executable._objcopy,
        arguments = ["-O", "binary", elf.path, binary.path],
        inputs = [elf],
        tools = ctx.files._toolchain,
        outputs = [binary],
        mnemonic = "BtM3Objcopy",
    )

    header = ctx.outputs.header
    ctx.actions.run(
        executable = ctx.executable._header,
        arguments = [elf.path, binary.path, header.path],
        inputs = [elf, binary],
        outputs = [header],
        mnemonic = "BtM3Header",
    )

    return [
        DefaultInfo(files = depset([header])),
        OutputGroupInfo(elf = depset([elf]), binary = depset([binary])),
    ]

switch_bt_fw_payload = rule(
    implementation = _payload_impl,
    attrs = _TOOLCHAIN_ATTRS | {
        "srcs": attr.label_list(allow_files = [".c", ".S"], mandatory = True),
        "hdrs": attr.label_list(allow_files = [".h"]),
        "link_script": attr.label(allow_single_file = True, mandatory = True),
        "header": attr.output(mandatory = True),
        "_header": attr.label(default = ":payload_header", executable = True, cfg = "exec"),
    },
)

def _test_image_impl(ctx):
    objs = []
    compile_flags = _COMMON_CFLAGS + ["-DSWITCH_BT_FW_TEST=1", "-c"]
    for src in ctx.files.srcs:
        obj = ctx.actions.declare_file(ctx.label.name + "_objs/" + src.basename.rsplit(".", 1)[0] + ".o")
        args = ctx.actions.args()
        args.add_all(compile_flags)
        args.add(src)
        args.add("-o", obj)
        ctx.actions.run(
            executable = ctx.executable._gcc,
            arguments = [args],
            inputs = [src] + ctx.files.hdrs,
            tools = ctx.files._toolchain,
            outputs = [obj],
            mnemonic = "BtM3Compile",
            env = {"PATH": "/usr/bin:/bin"},
        )
        objs.append(obj)

    elf = ctx.actions.declare_file(ctx.label.name + ".elf")
    link_flags = _COMMON_CFLAGS + [
        "-Wl,--build-id=none,--gc-sections,--fatal-warnings,--no-warn-rwx-segments",
        "-T",
        ctx.file.link_script.path,
    ]
    _link(ctx, elf, link_flags, objs, objs + [ctx.file.link_script])
    return [DefaultInfo(files = depset([elf]))]

switch_bt_fw_test_image = rule(
    implementation = _test_image_impl,
    attrs = _TOOLCHAIN_ATTRS | {
        "srcs": attr.label_list(allow_files = [".c", ".S"], mandatory = True),
        "hdrs": attr.label_list(allow_files = [".h"]),
        "link_script": attr.label(allow_single_file = True, mandatory = True),
    },
)
