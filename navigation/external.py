from importlib import import_module

from .base import NavigationAdapter


def load_external_navigation(config):
    entry = config.get("external_adapter")
    if not entry:
        raise ValueError("external 模式需要提供实验室实际导航适配器 navigation.external_adapter")
    module, name = entry.split(":", 1)
    adapter = getattr(import_module(module), name)(config.get("external_options", {}))
    if not isinstance(adapter, NavigationAdapter) or adapter.operator_required:
        raise TypeError("自动导航适配器必须实现 NavigationAdapter")
    return adapter
