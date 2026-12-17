# Experimental continuation reserve guard

Strict SITL run 50050717740 observed an outbound leg followed by emergency
landing: at 208.078 m, reported SoC 0.63622, nominal available energy 5.23469 Wh,
required return energy 4.84083 Wh, residual 0.39386 Wh, minimum additional
reserve 0.5 Wh, and Wilson lower bound 0.91534. Continuation failed its chance
constraint, while return failed the reserve gate. Emergency fallback was selected.
The earlier continuation score used the total available energy instead of
the residual after the modeled return.

The optional continuation guard uses available energy minus expected home
return energy as the residual for continuation, hold and reduced speed,
and requires this residual to cover the existing minimum reserve plus
a configurable buffer. All existing chance and recovery constraints remain.
The default is off; the synthetic high-risk ROS configuration enables a
1 Wh heuristic buffer as an explicitly experimental intervention. It is not
a bound on next-step consumption or a certified safety margin. Test the
new configuration against unchanged strict SITL criteria. It may induce
earlier returns; it does not guarantee RTL or resolve airborne SLAM.
The existing battery reserve and additional policy reserve are both retained.
