"""ROS-independent mission state and interruption generation tokens."""


class MissionController:
    def __init__(self):
        self.state='IDLE'; self.running=False; self.generation=0; self.message='Waiting for /mission/start'

    def start(self):
        self.generation+=1; self.running=True
        self.transition('SELECTING','Choosing a reachable waste item')
        return self.generation

    def resume(self):
        return self.start()

    def pause(self,reason='Mission paused'):
        self.generation+=1; self.running=False; self.transition('PAUSED',reason)

    def stop(self,reason='Mission stopped'):
        self.generation+=1; self.running=False; self.transition('STOPPED',reason)

    def transition(self,state,message=''):
        self.state,self.message=state,message
        if state in ('COMPLETED','BLOCKED','ERROR'):
            self.running=False

    def next_decision(self,inventory,available_count):
        if inventory.load>=inventory.capacity or (inventory.load and (inventory.remaining==0 or available_count==0)):
            return 'RETURNING'
        if inventory.remaining==0 and inventory.load==0:
            return 'COMPLETED'
        if available_count==0:
            return 'BLOCKED'
        return 'SELECTING'
