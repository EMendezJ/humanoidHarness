# pick_can

Goal: pick up the green can with the hand on its side of the table and lift it.

Arguments of `main`: `color` (default `"verde"`).

Start: both hands empty, the arms armed, one object of that color on the table that one hand can reach.

Success test: `status` shows that one hand holds the can, and in the simulator the can is more than 5 cm
higher than at the start (`check()`).
