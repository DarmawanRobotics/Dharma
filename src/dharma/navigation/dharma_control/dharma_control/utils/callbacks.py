"""Fail-safe wrappers of the mux's callbacks: an exception engages the e-stop."""

from __future__ import annotations

from rcl_interfaces.msg import SetParametersResult

INTERNAL_ERROR = 'internal error'


def guarded(callback, fail):
    """Return callback wrapped so an exception goes to fail(error)."""

    def run(*args):
        try:
            callback(*args)
        except Exception as error:
            fail(error)

    return run


def guarded_service(callback, fail):
    """Return a service callback wrapped so an exception goes to fail(error) and is answered."""

    def run(request, response):
        try:
            return callback(request, response)
        except Exception as error:
            fail(error)
            response.success, response.message = False, f'{INTERNAL_ERROR}: {error}'
            return response

    return run


def freeze_robot(params) -> SetParametersResult:
    """Robot geometry and limits are safety parameters: read-only after start."""
    frozen = [p.name for p in params if p.name.startswith('robot.')]
    if frozen:
        return SetParametersResult(successful=False, reason=f'read-only: {frozen}')
    return SetParametersResult(successful=True)
