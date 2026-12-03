def register_modules(registry):
    registry.register(
        name = "drivers/misc/focus_ring_bridge",
        out = "focus_ring_bridge.ko",
        config = "CONFIG_FOCUS_RING_BRIDGE",
        srcs = [
            # do not sort
            "drivers/misc/focus_ring_bridge/focus_ring_bridge.c",
        ],
    )
