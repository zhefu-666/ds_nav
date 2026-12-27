#!/usr/bin/env python3
"""Compatibility entry for rmul.gazebo_backend."""
if __package__:
    from ._ds_entry import redirect
else:
    from _ds_entry import redirect

redirect(__name__, 'rmul.gazebo_backend')
