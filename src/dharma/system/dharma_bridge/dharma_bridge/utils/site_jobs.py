"""Site commands that call the stack in stages (load_site, mapping_stop), and the holds of jobs."""

from __future__ import annotations

from std_srvs.srv import Trigger

from dharma_bridge.core.sites import clean
from dharma_bridge.utils.clients import Chain, Step
from dharma_interfaces.srv import LoadSite

LOAD = 'site/load'
HOLD_CHANGE, HOLD_TAGS = 'change', 'tags'  # the holds: a load_site or mapping_start, a record_tags
ORIGIN = 'localization/assume_origin'
SAVE = 'mapping/save'
STOP = 'mapping/stop'


def clean_judge(response) -> tuple:
    """Return (ok, message) of a stack answer, its message one line without a path."""
    return bool(response.success), clean(response.message)


class LoadJob:
    """load_site: site/load (long timeout), then localization/assume_origin when asked."""

    def __init__(
        self, clients, site: str, origin: bool, timeouts: tuple, now: float, load=True, loaded=None
    ):
        self.site, self.origin = site, origin
        self._clients = clients
        self._long, self._short = timeouts
        self._load = load  # False: the site is active already, only its start point
        self._on_loaded = loaded  # called with the site once site/load is ok
        self._origin_stage = not self._load
        if self._load:
            step = Step(LoadSite, LOAD, LoadSite.Request(site=site), judge=clean_judge)
            self._chain = Chain(clients, [step], self._long, now)
        else:
            self._chain = self._assume_origin(now)

    def poll(self, now: float) -> tuple | None:
        """Return None while it runs, then the answer (ok, message, data)."""
        result = self._chain.poll(now)
        if result is None:
            return None
        ok, message, _ = result
        if self._origin_stage:
            return self._origin_answer(ok, message)
        if not ok:
            return False, message, None
        if self._on_loaded is not None:
            self._on_loaded(self.site)
        if not self.origin:
            return True, f'loaded {self.site}', self._data(False)
        self._origin_stage = True
        self._chain = self._assume_origin(now)
        return self.poll(now)  # a missing service answers at once

    def _assume_origin(self, now: float) -> Chain:
        step = Step(Trigger, ORIGIN, Trigger.Request(), judge=clean_judge)
        return Chain(self._clients, [step], self._short, now)

    def _origin_answer(self, ok: bool, message: str) -> tuple:
        site = self.site
        if not self._load:  # the site was active already: the start point is all it did
            if ok:
                return True, f'{site} localized at its start point', self._data(True)
            return False, message, None
        if ok:
            return True, f'loaded {site}, localized at its start point', self._data(True)
        return True, f'loaded {site}, not localized: {message}', self._data(False)

    def _data(self, localized: bool) -> dict:
        return {'site': self.site, 'localized': localized}


class StopJob:
    """mapping_stop: mapping/save first when asked (its failure ends it), then mapping/stop."""

    def __init__(self, clients, site: str | None, save: bool, timeout: float, now: float):
        self.site = site or ''
        self.saving = save and site is not None  # nothing to save while not mapping
        steps = [Step(Trigger, SAVE, Trigger.Request(), judge=clean_judge)] if self.saving else []
        steps.append(Step(Trigger, STOP, Trigger.Request(), judge=clean_judge))
        # the calls share timeout: the whole job ends within it, as the app waits for it
        self._chain = Chain(clients, steps, timeout / len(steps), now)

    def poll(self, now: float) -> tuple | None:
        """Return None while it runs, then the answer (ok, message, data)."""
        result = self._chain.poll(now)
        if result is None:
            return None
        ok, message, _ = result
        if not ok:
            return False, message, None
        if self.saving:
            message = f'map of {self.site} saved, mapping stopped'
        return True, message, {'site': self.site, 'saved': self.saving}


class Holds:
    """What this bridge's own jobs hold: a site change (HOLD_CHANGE), a record_tags (HOLD_TAGS)."""

    # A hold lasts from begin() until its job ends (end()), at the latest until its deadline. A
    # session end drops a job's answer, not the job: jobs() are the ones still running, polled
    # on unanswered (quietly) so that their end lifts the hold.

    def __init__(self):
        self._held: dict = {}  # kind -> (token, deadline) of the newest hold of that kind
        self._jobs: dict = {}  # token -> (job, end(ok)) while the job runs

    def begin(self, kind: str, now: float, sec: float) -> object:
        """Hold kind for sec at most; return the token that end() takes."""
        token = object()
        self._held[kind] = (token, now + sec)
        return token

    def track(self, token, job, end):
        """Note the job of token and what its end does, end(ok), for jobs()."""
        self._jobs[token] = (job, end)

    def end(self, kind: str, token):
        """Lift the hold of token's job, which ended (a newer hold of kind stays)."""
        self._jobs.pop(token, None)
        held = self._held.get(kind)
        if held is not None and held[0] is token:
            del self._held[kind]

    def held(self, kind: str, now: float) -> bool:
        """Return True while kind is held."""
        held = self._held.get(kind)
        return held is not None and now < held[1]

    def jobs(self) -> list:
        """Return (job, end) of every job that has not ended."""
        return list(self._jobs.values())


def quietly(end):
    """Return the poll of a job whose session ended: end(ok) once it ends, no answer."""

    def poll(job, now: float) -> bool:
        result = job.poll(now)
        if result is not None:
            end(result[0])
        return result is not None

    return poll
