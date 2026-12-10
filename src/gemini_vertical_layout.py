"""Mounting origin and support profile for the straight-down camera."""

CAMERA_ORIGIN = (0, -54.0, 16.0)


def web_outline():
    # The two ends overlap the pads so the bracket is a single solid.
    return [
        (-49.2, 27.4),
        (-48.2, 19.2),
        (-59.8, 19.2),
        (-56.5, 24.0),
        (-51.5, 35.8),
        (-49.2, 37.4),
    ]
