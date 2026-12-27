#!/usr/bin/env python3
"""Compatibility entry for learning.hitl."""
if __package__:
    from ._ds_entry import redirect
else:
    from _ds_entry import redirect

if __name__ == '__main__':
    if __package__:
        from .sim_rm_arena_duel import main
    else:
        from sim_rm_arena_duel import main
    main(record_by_default=True)
else:
    redirect(__name__, 'learning.hitl')
