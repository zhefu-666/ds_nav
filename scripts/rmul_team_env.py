#!/usr/bin/env python3
"""Compatibility entry for learning.team_env."""
if __package__:
    from ._ds_entry import redirect
else:
    from _ds_entry import redirect

redirect(__name__, 'learning.team_env')
