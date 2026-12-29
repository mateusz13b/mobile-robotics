"""Independent acceptance of the authoritative inventory transaction boundary."""

from concurrent.futures import ThreadPoolExecutor

import pytest

from cleaner_app.robot.kinematics import Pose2D
from cleaner_app.world.generation import WasteItem
from cleaner_app.world.inventory import InventoryStore


def items(count=10):
    return [WasteItem(i,'plastic',1.1,1.0,.03) for i in range(count)]


def store(count=10,capacity=4):
    result=InventoryStore(items(count),capacity=capacity,station=(1.,1.))
    result.update_robot(Pose2D(1.,1.,0.),0.,0.,0.,'auto')
    result.update_robot(Pose2D(1.,1.,0.),0.,0.,.25,'auto')
    return result


def test_full_finite_cycle_unloads_four_four_two_and_finishes_empty():
    ledger=store()
    for identity in range(10):
        now=.25+identity*.05
        ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,now,'auto')
        result=ledger.collect(identity,f'collect-{identity}',now)
        assert result.success,result.message
        assert 0<result.inventory.load<=4
        if result.inventory.load==4 or identity==9:
            unloaded=ledger.unload(f'unload-{identity}',now)
            assert unloaded.success,unloaded.message
            assert unloaded.inventory.load==0
    final=ledger.snapshot()
    assert final.collected_total==10
    assert final.unloaded_total==10
    assert final.remaining==0
    assert final.load==0
    assert final.unload_count==3
    assert tuple(final.unload_history)==(4,4,2)
    assert not final.carried_ids
    assert not ledger.remaining_items


def test_success_replay_is_idempotent_and_does_not_restore_an_old_snapshot():
    ledger=store()
    first=ledger.collect(0,'operation-a',.25)
    assert first.success
    second=ledger.collect(1,'operation-b',.25)
    assert second.success and second.inventory.load==2
    replay=ledger.collect(0,'operation-a',.25)
    assert replay.success and replay.already_applied
    assert replay.inventory.load==first.inventory.load==1
    assert ledger.snapshot().load==2
    assert ledger.snapshot().collected_total==2
    assert ledger.snapshot().remaining==8


def test_same_waste_with_another_operation_cannot_increment_load_twice():
    ledger=store()
    assert ledger.collect(0,'a',.25).success
    ledger.collect(0,'b',.25)
    snapshot=ledger.snapshot()
    assert snapshot.load==snapshot.collected_total==1
    assert snapshot.remaining==9


def test_unknown_id_and_full_container_have_no_side_effects():
    ledger=store(capacity=1)
    before=ledger.snapshot()
    assert not ledger.collect(999,'unknown',.25).success
    assert ledger.snapshot()==before
    assert ledger.collect(0,'first',.25).success
    before=ledger.snapshot()
    assert not ledger.collect(1,'full',.25).success
    assert ledger.snapshot()==before


def test_not_stopped_failure_can_be_retried_with_the_same_operation_id():
    ledger=store()
    ledger.update_robot(Pose2D(1.,1.,0.),.1,0.,1.,'auto')
    result=ledger.collect(0,'retry',1.)
    assert not result.success and result.code=='NOT_STOPPED'
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,1.1,'auto')
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,1.31,'auto')
    result=ledger.collect(0,'retry',1.31)
    assert result.success and not result.already_applied
    assert ledger.snapshot().load==1


def test_collect_rejects_far_position_and_stale_odometry():
    ledger=store()
    before=ledger.snapshot()
    ledger.update_robot(Pose2D(2.,2.,0.),0.,0.,.25,'auto')
    assert not ledger.collect(0,'far',.25).success
    assert ledger.snapshot()==before
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,.3,'auto')
    assert not ledger.collect(0,'stale',1.).success
    assert ledger.snapshot()==before


def test_unload_requires_station_stopped_robot_and_is_idempotent():
    ledger=store()
    assert ledger.collect(0,'collect',.25).success
    ledger.update_robot(Pose2D(2.,2.,0.),0.,0.,.3,'auto')
    assert not ledger.unload('unload',.3).success
    ledger.update_robot(Pose2D(1.,1.,0.),.1,0.,.4,'auto')
    assert not ledger.unload('unload',.4).success
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,.5,'auto')
    ledger.update_robot(Pose2D(1.,1.,0.),0.,0.,.71,'auto')
    result=ledger.unload('unload',.71)
    assert result.success
    replay=ledger.unload('unload',.71)
    assert replay.success and replay.already_applied
    assert ledger.snapshot().unloaded_total==1
    assert ledger.snapshot().unload_count==1
    assert tuple(ledger.snapshot().unload_history)==(1,)


def test_atomic_collect_cannot_overfill_when_two_requests_race():
    ledger=store(count=2,capacity=1)
    with ThreadPoolExecutor(max_workers=2) as executor:
        futures=[executor.submit(ledger.collect,i,f'op-{i}',.25) for i in range(2)]
        results=[future.result() for future in futures]
    assert sum(result.success for result in results)==1
    final=ledger.snapshot()
    assert final.load==final.collected_total==1
    assert final.remaining==1


def test_stop_mode_forbids_inventory_mutations():
    ledger=store()
    before=ledger.snapshot()
    ledger.set_mode('stop')
    assert not ledger.collect(0,'stop',.25).success
    assert ledger.snapshot()==before


def test_old_unload_replay_cannot_empty_a_new_batch():
    ledger=store()
    assert ledger.collect(0,'first-item',.25).success
    first_unload=ledger.unload('unload-a',.25)
    assert first_unload.success and first_unload.inventory.load==0
    assert ledger.collect(1,'second-item',.25).success
    before=ledger.snapshot()
    replay=ledger.unload('unload-a',.25)
    assert replay.success and replay.already_applied
    assert replay.inventory==first_unload.inventory
    assert ledger.snapshot()==before
    assert ledger.snapshot().load==1
    assert tuple(ledger.snapshot().unload_history)==(1,)


def test_operation_id_cannot_be_reused_for_another_item_or_operation():
    ledger=store()
    assert ledger.collect(0,'operation',.25).success
    before=ledger.snapshot()
    other_item=ledger.collect(1,'operation',.25)
    assert not other_item.success and other_item.code=='CONFLICT'
    assert ledger.snapshot()==before
    another_operation=ledger.unload('operation',.25)
    assert not another_operation.success and another_operation.code=='CONFLICT'
    assert ledger.snapshot()==before
