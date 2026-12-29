"""Reactive fallback trees for simulation. Each leaf requests one masked route action."""
import numpy as np

from rmul.team_policy import ACTIONS, FEATURES

STYLES = ('press', 'anchor', 'relay')


class SentryTree:
    def __init__(self, style):
        if style not in STYLES:
            raise ValueError(style)
        self.style = style

    def select(self, x, mask, rng=None):
        return np.asarray([self.tick(dict(zip(FEATURES, row)), allowed)
                           for row, allowed in zip(x, mask)])

    def tick(self, o, allowed):
        if allowed.sum() == 1:
            return int(allowed.argmax())
        # The historical 'infantry' bit identifies seat 3 in the shared input layout.
        lead, support = o['omni_sentry'], o['infantry']
        contact = o['visible'] > 0
        contested = o['mid_enemy'] or o['mid_owner'] <= 0
        recover = o['hp'] < (.32 if lead else .45)
        late = o['remaining'] < .2 and o['control'] < o['enemy_control']
        if self.style == 'press':
            branches = ((lead and contested, 'flank'),
                        (support and o['near_here'] and not late, 'hold'),
                        (not lead and not support and contact, 'hold'))
        elif self.style == 'anchor':
            branches = ((late, 'flank'),
                        (support and o['near_enemy'], 'engage'),
                        (support or contact or not contested, 'hold'))
        else:
            # Alternate the two central seats when the leader needs relief.
            relief = 0 < o['hp1'] < .5 or (o['hp1'] == 0 and o['hp7'] > 0)
            branches = ((support and (relief or o['near_enemy']), 'flank'),
                        (support, 'hold'), (lead and relief, 'hold'),
                        (not lead and relief, 'flank'),
                        (not lead and not contact, 'hold'))
        for condition, action in ((recover, 'retreat_heal'), *branches, (True, 'engage')):
            index = ACTIONS.index(action)
            if condition and allowed[index]:
                return index
        return int(allowed.argmax())
