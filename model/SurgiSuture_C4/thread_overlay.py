"""Call after stabilized inference on a 1280x720 BGR stream, once per frame."""
import numpy as np
if __package__:
    from .repair import repair
else:
    from repair import repair
if __package__:
    from .coral_overlay import paint
else:
    from coral_overlay import paint

class ThreadOverlay:
    def __init__(self):
        self.reset()

    def reset(self):
        """Call once at a camera change, seek, or start of a new video."""
        self.previous=None

    def update(self, bgr, labels):
        if bgr.shape != (720,1280,3) or bgr.dtype != np.uint8:
            raise ValueError("Expected uint8 BGR 1280x720")
        if labels.shape != bgr.shape[:2] or labels.dtype != np.uint8 or labels.max()>2:
            raise ValueError("Expected 0 background, 1 needle, 2 thread, uint8")
        needle=np.uint8(labels==1)
        thread=np.uint8(labels==2)
        fixed=repair(bgr,needle,thread,self.previous)
        self.previous=thread
        return needle+2*fixed,paint(bgr,needle,fixed)
