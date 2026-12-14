"""Control-flow signal: cancel approach before selecting a nearer queued task."""
class TaskPriorityChanged(RuntimeError):
    pass
