"""The menu tree: sections, nodes, parameter groups, options; and search."""

from __future__ import annotations

from dataclasses import dataclass, field

from dharma_console.core.envfile import EnvKey
from dharma_console.core.envstore import EnvStore
from dharma_console.core.options import Option
from dharma_console.core.store import ConfigStore

SECTION_ORDER = (
    'Navigation',
    'Control',
    'Perception',
    'Localization',
    'Odometry',
    'Mapping',
    'Health',
    'Simulation',
)
OTHER = 'Other nodes'


@dataclass
class Item:
    """One menu line: a submenu, a node option or an env key."""

    label: str
    menu: Menu | None = None
    option: Option | None = None
    env: EnvKey | None = None


@dataclass
class Menu:
    """A titled list of items."""

    title: str
    items: list[Item] = field(default_factory=list)


def build_menu(title: str, store: ConfigStore, env: EnvStore | None, env_name: str = '') -> Menu:
    """Return the top menu: sections in the usual order, launch options, other nodes."""
    sections: dict[str, list[str]] = {}
    for node in store.nodes:
        spec = store.registry.nodes.get(node)
        sections.setdefault(spec.section if spec else OTHER, []).append(node)
    order = [s for s in SECTION_ORDER if s in sections]
    order += sorted(s for s in sections if s not in SECTION_ORDER and s != OTHER)
    top = Menu(title)
    for name in order:
        top.items.append(Item(name, menu=section_menu(name, sections[name], store)))
    if env is not None:
        label = f'Launch options ({env_name})' if env_name else 'Launch options'
        top.items.append(Item(label, menu=env_menu(label, env)))
    if OTHER in sections:
        top.items.append(Item(OTHER, menu=section_menu(OTHER, sections[OTHER], store)))
    return top


def section_menu(title: str, nodes: list[str], store: ConfigStore) -> Menu:
    """Return a section's menu: one submenu per node."""
    menu = Menu(title)
    for node in sorted(nodes):
        menu.items.append(Item(node, menu=group_menu(node, store.nodes[node], 0)))
    return menu


def group_menu(title: str, options: list[Option], depth: int) -> Menu:
    """Group options by their dotted name at depth: groups become submenus, in order."""
    menu, groups = Menu(title), {}
    for option in options:
        parts = option.name.split('.')
        if len(parts) <= depth + 1:
            menu.items.append(Item(parts[-1], option=option))
            continue
        head = parts[depth]
        if head not in groups:
            groups[head] = []
            menu.items.append(Item(head))
        groups[head].append(option)
    for item in menu.items:
        if item.option is None and item.menu is None:
            members = groups[item.label]
            if len(members) == 1:
                item.label = '.'.join(members[0].name.split('.')[depth:])
                item.option = members[0]
            else:
                item.menu = group_menu(item.label, members, depth + 1)
    return menu


def env_menu(title: str, env: EnvStore) -> Menu:
    """Return the env keys as a flat menu."""
    return Menu(title, [Item(k.name, env=k) for k in env.keys])


def walk(menu: Menu):
    """Yield every item below a menu, depth first."""
    for item in menu.items:
        yield item
        if item.menu is not None:
            yield from walk(item.menu)


def search(menu: Menu, text: str) -> Menu:
    """Return the options and env keys whose name, node or doc contains the text."""
    needle = text.lower().strip()
    found = Menu(f'Search: {text}')
    for item in walk(menu):
        if item.option is not None:
            o = item.option
            haystack = f'{o.node} {o.name} {o.doc}'.lower()
            label = f'{o.node}: {o.name}'
        elif item.env is not None:
            haystack = f'{item.env.name} {item.env.doc}'.lower()
            label = item.env.name
        else:
            continue
        if needle and needle in haystack:
            found.items.append(Item(label, option=item.option, env=item.env))
    return found
