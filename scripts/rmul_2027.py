#!/usr/bin/env python3
"""Compatibility entry for rmul.rules_2027."""
if __package__:
    from ._ds_entry import redirect
else:
    from _ds_entry import redirect

redirect(__name__, 'rmul.rules_2027')
