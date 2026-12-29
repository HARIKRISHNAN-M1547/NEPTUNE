# usage: bash move.sh forward|back|left|right|up|down|stop
T=5
case "$1" in
 forward) v="$T $T $T $T 0";; back) v="-$T -$T -$T -$T 0";;
 left) v="$T -$T -$T $T 0";; right) v="-$T $T $T -$T 0";;
 up) v="0 0 0 0 $T";; down) v="0 0 0 0 -$T";;
 stop) v="0 0 0 0 0";; *) echo "use: forward back left right up down stop"; exit 1;;
esac
read fr fl rl rr vert <<< "$v"
send() { gz topic -t /model/neptune/joint/$1_joint/cmd_thrust -m gz.msgs.Double -p "data: $2"; }
send h_fr $fr; send h_fl $fl; send h_rl $rl; send h_rr $rr
for n in v_fr v_fl v_rl v_rr; do send $n $vert; done
