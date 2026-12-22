"""Bounded, thread-safe operational events, without credentials or request bodies."""
from collections import deque
import copy
import threading
import time
from uuid import uuid4


class EventLog:
    def __init__(self, capacity=500):
        self.items=deque(maxlen=capacity);self.lock=threading.Lock()
        self.sequence=0;self.stream_id=uuid4().hex;self.throttles={}

    def add(self, level, component, message, *, throttle=None, **details):
        with self.lock:
            if throttle:
                key=(component,message);now=time.monotonic()
                if now-self.throttles.get(key,-float('inf'))<throttle:return
                if len(self.throttles)>200:self.throttles.clear()
                self.throttles[key]=now
            self.sequence+=1
            self.items.append(dict(id=self.sequence,timestamp=time.time(),level=level,
                                   component=component,message=message,details=copy.deepcopy(details)))

    def read(self, after=0, limit=200):
        with self.lock:
            items=[item for item in self.items if item['id']>after][:limit]
            return dict(stream_id=self.stream_id,items=copy.deepcopy(items),
                        cursor=items[-1]['id'] if items else self.sequence,
                        oldest_id=self.items[0]['id'] if self.items else 0,
                        truncated=bool(after and self.items and after<self.items[0]['id']-1))
