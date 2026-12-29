# Authoritative world state; revisions increase only for applied operations.
std_msgs/Header header
uint64 revision
uint32 load
uint32 capacity
uint32 collected_total
uint32 unloaded_total
uint32 remaining
uint32 unload_count
int32[] carried_ids
uint32[] unload_history
