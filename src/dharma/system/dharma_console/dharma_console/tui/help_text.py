"""The help of a menu line: what it does, its range and where its value comes from."""

from __future__ import annotations

from dharma_console.core.menu import Item
from dharma_console.core.options import Option, format_choice, format_value
from dharma_console.core.session import ConfigSession


def lines(session: ConfigSession, item: Item, short: bool = False) -> list[str]:
    """Return the help lines of an option or env key (short: for the edit dialog)."""
    if item.option is not None:
        return _option(session, item.option, short)
    if item.env is not None:
        env = session.env
        out = [item.env.doc or 'no description']
        out.append(f'example value: {item.env.default or "(empty)"}')
        out.append(f'value: {env.value(item.env) or "(empty)"} ({env.source(item.env)})')
        out.append(f'file: {session.product.env_file}')
        return out
    return [f'{len(item.menu.items)} entries' if item.menu else '']


def _option(session: ConfigSession, option: Option, short: bool) -> list[str]:
    out = [option.doc or 'no description']
    facts = []
    if option.unit:
        facts.append(f'unit {option.unit}')
    if option.minimum is not None or option.maximum is not None:
        low = '' if option.minimum is None else format_value(option.minimum)
        high = '' if option.maximum is None else format_value(option.maximum)
        facts.append(f'range {low}..{high}')
    if option.choices:
        facts.append('one of ' + ', '.join(format_choice(c) for c in option.choices))
    if option.kind == 'list':
        facts.append('a list: a, b, c')
    if facts:
        out.append(', '.join(facts))
    if short:
        return [
            *out,
            f'type {option.kind}, default {format_value(session.store.inherited(option)[0])}',
        ]
    out += ['', f'node {option.node}, parameter {option.name} ({option.kind})']
    if not option.raw:
        out.append('can change live (ros2 param set)' if option.live else 'read at start only')
    out += ['', 'Where the value comes from (lowest first):']
    if not option.raw:
        out.append(f'  Dharma default   {format_value(option.default)}')
    for label, value in session.store.layers.values(option.node, option.name):
        out.append(f'  {label:<16} {format_value(value)}')
    store = session.store
    if store.in_site(option):
        site = store.site[option.node][option.name]
        out.append(f'  {"site file":<16} {format_value(site)}')
    if option.key in store.pending:
        out.append(f'  {"unsaved":<16} {format_value(store.value(option))}')
    out.append(f'In use after saving: {format_value(store.value(option))}')
    return out
