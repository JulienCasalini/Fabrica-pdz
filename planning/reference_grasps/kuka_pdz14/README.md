# Reference full-PDZ grasp caches

These two pickle files are compact candidate caches from the successful full
PDZ 14 mm-pad search.  The 8 mm reproduction pipeline uses only their proven
flange orientations and IK branches.  It converts the jaw opening and rechecks
every individual grasp, retract, workcell collision, and dual-arm pair against
the complete 8 mm PDZ collision model.

Keeping these caches avoids making reproduction depend on rediscovering rare
wrist-roll samples.  They are Python 3.10 pickle files; use
`environment-kuka-pdz8.yml`.
