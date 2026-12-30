Run 32: right wheel 1 % too large (radius_error 0.01), new robot. FAILED, not kept as a measurement.
Cause: at start-up, the reply of the speed mask server was lost (navigation.log:
'failed to send response to /filter_mask_server/change_state (timeout)', then 'Filter mask was not received').
Without the filter, the robot drove at 1 m/s in the 0.3 and 0.4 m/s zones, then got stuck 0.40 m from the goal.
run_mission.sh now refuses to start without the filter. Same run done again: run 33.
