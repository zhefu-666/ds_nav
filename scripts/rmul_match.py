#!/usr/bin/env python3
"""Compatibility entry for rmul.match."""
if __package__:
    from ._ds_entry import redirect
else:
    from _ds_entry import redirect

redirect(__name__, 'rmul.match')
