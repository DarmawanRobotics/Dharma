"""Site commands on disk: list_sites, rename_site and delete_site."""

from __future__ import annotations

import os

from dharma_bridge.core.routes import rename_no_replace
from dharma_bridge.core.sites import (
    EXISTS,
    SAME_NAME,
    TRASH,
    name_refusal,
    site_dir,
    site_list,
    trash_path,
)
from dharma_utils.io import expand, fsync_dir


class SiteFiles:
    """The site commands that read or move site directories (a mixin of Sites)."""

    def _list_sites(self, command, now: float):
        active, live = self.site, self._link.live
        with self._node.lock.unlocked():  # every site's directory and routes outside the lock
            count, entries = site_list(self._sites_dir, active)
        self._finish(live, command.id, True, f'{count} sites', entries)

    def _rename_site(self, command, now: float):
        site, to = command.args.get('site'), command.args.get('to')
        refusal = name_refusal('site', site) or name_refusal('to', to) or self._other(site)
        if refusal is None and to == site:
            refusal = SAME_NAME.format(site)
        if refusal is None and os.path.lexists(site_dir(self._sites_dir, to)):
            refusal = EXISTS.format(to)
        refusal = refusal or self.busy(now)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        root = expand(self._sites_dir)
        try:
            rename_no_replace(os.path.join(root, site), os.path.join(root, to))
            fsync_dir(root)
        except FileExistsError:  # made meanwhile: never replaced
            self._refuse(command, EXISTS.format(to))
            return
        except OSError as error:
            self._node.log.warning('site not renamed', site=site, to=to, error=str(error))
            self._refuse(command, f'{site} could not be renamed')
            return
        self._node.log.info('site renamed', site=site, to=to)
        self._commands.finish(command.id, True, f'renamed {site} to {to}', {'site': to})

    def _delete_site(self, command, now: float):
        site = command.args.get('site')
        refusal = name_refusal('site', site) or self._other(site) or self.busy(now)
        if refusal is not None:
            self._refuse(command, refusal)
            return
        root = expand(self._sites_dir)
        try:
            os.makedirs(os.path.join(root, TRASH), exist_ok=True)
            target = trash_path(self._sites_dir, site)  # the bridge alone writes the trash
            if target is None:
                raise OSError(f'no free name for {site} in {TRASH}')
            os.rename(os.path.join(root, site), target)
            fsync_dir(os.path.dirname(target))
            fsync_dir(root)
        except OSError as error:
            self._node.log.warning('site not deleted', site=site, error=str(error))
            self._refuse(command, f'{site} could not be deleted')
            return
        kept = os.path.relpath(target, root)
        self._node.log.info('site deleted', site=site, kept=kept)
        self._commands.finish(command.id, True, f'deleted {site}', {'site': site})
