"""Authoritative, atomic and idempotent collection transactions.

Only successful operations enter the ledger. A failed NOT_STOPPED request can
therefore be retried with its original operation ID after the robot stops.
"""
from dataclasses import dataclass
import math
import threading


@dataclass(frozen=True)
class InventorySnapshot:
    revision: int
    load: int
    capacity: int
    collected_total: int
    unloaded_total: int
    remaining: int
    unload_count: int
    carried_ids: tuple
    unload_history: tuple


@dataclass(frozen=True)
class OperationResult:
    success: bool
    already_applied: bool
    code: str
    message: str
    inventory: InventorySnapshot


class InventoryStore:
    def __init__(self,items,capacity=4,station=(2.5,4.5),pickup_distance=.35,
                 dock_distance=.15,odom_timeout=.5,stop_duration=.2):
        if capacity<1 or int(capacity)!=capacity:
            raise ValueError('Container capacity must be a positive integer')
        if (len(station)!=2 or not all(math.isfinite(v) for v in
                (*station,pickup_distance,dock_distance,odom_timeout,stop_duration)) or
                min(pickup_distance,dock_distance,odom_timeout)<=0 or stop_duration<0):
            raise ValueError('Inventory safety limits must be positive')
        self.lock=threading.RLock()
        self.items={item.id:item for item in items}
        if len(self.items)!=len(items):
            raise ValueError('Waste IDs must be unique')
        self.capacity=int(capacity)
        self.station=tuple(station)
        self.pickup_distance,self.dock_distance=pickup_distance,dock_distance
        self.odom_timeout,self.stop_duration=odom_timeout,stop_duration
        self.carried=[]; self.collected=set(); self.unloaded=0; self.history=[]
        self.revision=0; self.ledger={}
        self.pose=None; self.received_at=-math.inf; self.stopped_since=None; self.mode='stop'

    @property
    def remaining_items(self):
        with self.lock:
            return tuple(self.items.values())

    def snapshot(self):
        with self.lock:
            return InventorySnapshot(self.revision,len(self.carried),self.capacity,len(self.collected),
                                     self.unloaded,len(self.items),len(self.history),
                                     tuple(self.carried),tuple(self.history))

    def set_mode(self,mode):
        with self.lock:
            if mode!=self.mode:
                self.stopped_since=None
            self.mode=mode

    def update_robot(self,pose,linear,angular,received_at,mode):
        with self.lock:
            values=(pose.x,pose.y,pose.yaw,linear,angular,received_at)
            if not all(math.isfinite(v) for v in values):
                self.pose=None; self.stopped_since=None; self.received_at=-math.inf
                return
            if received_at<self.received_at:
                return
            if mode!=self.mode or received_at-self.received_at>self.odom_timeout:
                self.stopped_since=None
            self.mode=mode; self.pose=pose; self.received_at=received_at
            if abs(linear)<=.02 and abs(angular)<=.05:
                if self.stopped_since is None:
                    self.stopped_since=received_at
            else:
                self.stopped_since=None

    def _result(self,success,code,message,already=False):
        return OperationResult(success,already,code,message,self.snapshot())

    def _cached(self,key,signature):
        if not isinstance(key,str) or not key.strip() or len(key)>200:
            return self._result(False,'INVALID_ID','A nonempty operation ID of at most 200 characters is required')
        if key in self.ledger:
            previous_signature,result=self.ledger[key]
            if previous_signature!=signature:
                return self._result(False,'CONFLICT','Operation ID was already used for a different request')
            return OperationResult(True,True,result.code,result.message,result.inventory)
        if len(self.ledger)>=4096:
            return self._result(False,'LEDGER_FULL','Operation ledger is full; restart the finite world')
        return None

    def _safe(self,now):
        if self.mode!='auto':
            return self._result(False,'NOT_AUTO','Collection and unloading require auto mode')
        if (not math.isfinite(now) or self.pose is None or now<self.received_at or
                now-self.received_at>self.odom_timeout):
            return self._result(False,'STALE_ODOM','Fresh odometry is required')
        if self.stopped_since is None or now-self.stopped_since+1e-9<self.stop_duration:
            return self._result(False,'NOT_STOPPED','Robot must be continuously stopped before a transaction')
        return None

    def collect(self,waste_id,operation_id,now):
        with self.lock:
            signature=('collect',waste_id)
            result=self._cached(operation_id,signature)
            if result: return result
            if waste_id in self.collected:
                result=self._result(True,'ALREADY_COLLECTED','Item was already collected',True)
                self.ledger[operation_id]=(signature,result)
                return result
            if waste_id not in self.items:
                return self._result(False,'NOT_FOUND','Waste item does not exist')
            result=self._safe(now)
            if result: return result
            if len(self.carried)>=self.capacity:
                return self._result(False,'FULL','Container is full')
            item=self.items[waste_id]
            if math.hypot(self.pose.x-item.x,self.pose.y-item.y)>self.pickup_distance:
                return self._result(False,'TOO_FAR','Waste item is outside pickup distance')
            del self.items[waste_id]
            self.carried.append(waste_id); self.collected.add(waste_id); self.revision+=1
            result=self._result(True,'COLLECTED','Waste item collected')
            self.ledger[operation_id]=(signature,result)
            return result

    def unload(self,operation_id,now):
        with self.lock:
            signature=('unload',)
            result=self._cached(operation_id,signature)
            if result: return result
            result=self._safe(now)
            if result: return result
            if math.hypot(self.pose.x-self.station[0],self.pose.y-self.station[1])>self.dock_distance:
                return self._result(False,'NOT_AT_STATION','Unloading is allowed only at the station')
            if not self.carried:
                result=self._result(True,'ALREADY_EMPTY','Container is already empty',True)
            else:
                self.history.append(len(self.carried)); self.unloaded+=len(self.carried)
                self.carried.clear(); self.revision+=1
                result=self._result(True,'UNLOADED','Container unloaded at the station')
            self.ledger[operation_id]=(signature,result)
            return result
