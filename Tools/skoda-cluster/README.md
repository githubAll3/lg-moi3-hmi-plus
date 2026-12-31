# Phone maps on the Škoda LG MOI3 instrument cluster

Sources by lurii for Škoda firmware MU1989 (`MOI3_EU_SK_R9890L`, HMI `H42.325.153`) and MU1941 (`MOI3_EU_SK_R9410L`, HMI `H42.325.78`). They are separate from HMI+ and are not part of its installer. HMI+ itself is by [jilleb](https://github.com/jilleb/lg-moi3-hmi-plus); its licence and notices in this fork are unchanged.

| Phone | Stream | Path to the cluster |
|---|---|---|
| Android Auto | 1280 × 720 | hardware decoder → 1280 × 480 Wayland surface → factory encoder |
| CarPlay | 1280 × 480, requested from the phone | sent unchanged as MPEG-TS/RTP |

Status: tested off the car only. The cluster accepted test pictures sent with the same RTP format on MU1941.

- `aa_cluster_sk.c`: Android Auto receiver library with a CPU transcoder as a fallback (`h264*.h`, `tsrtp.h`, `nav.h`).
- `cp_send.c`, `cp_direct.py`: CarPlay sender and route owner.
- `videoqueue.h`: shared-memory frame queue.
- `aa_direct.py`: route owner of the CPU fallback.
- `port_libcarplay.py`, `port_video.py`: retarget the prebuilt MOI3 SmartLink libraries by James111223. The Python modules import helpers from that project. Neither the libraries nor any firmware files are included.

```sh
CC="zig cc -target aarch64-linux-gnu.2.17"
$CC -O3 -shared -fPIC -Wl,-soname,libandroidauto.so -o libandroidauto.so aa_cluster_sk.c -ldl -lpthread
$CC -O2 -shared -fPIC -fvisibility=hidden -Wl,-soname,libcpsend.so -o libcpsend.so cp_send.c -lpthread
```
