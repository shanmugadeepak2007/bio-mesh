# Bio Mesh — Hardware & Software Working Mechanism

## 1. What happens physically, moment by moment

1. **Sensors continuously feed data to the ESP32.** MAX30100 (heart rate) and
   MPU6050 (motion) are read every loop cycle (~every 50ms). GPS updates
   whenever a new satellite fix comes in.

2. **The ESP32 evaluates danger using BOTH signals together, never just one.**
   This directly solves the "resting/hiding soldier" problem you raised:
   - Motion alone being suspicious (still for a long time, or a fall impact)
     is **not enough** to trigger an alert.
   - Heart rate alone being abnormal is also **not enough** on its own.
   - **Only when both are true at the same time** does the node conclude the
     soldier is actually in danger, not just resting.

3. **If danger is confirmed, the node builds an "Alert Packet"** containing:
   soldier ID, event type (fall vs. stillness), heart rate, GPS coordinates,
   a unique message ID, and a hop counter starting at 0.

4. **The packet is broadcast over the nRF24L01 radio** — not addressed to any
   specific soldier, just sent out into the air on a shared address that
   every node listens to.

5. **Any node within physical radio range hears it.** That node checks: "have
   I seen this exact message ID before?" If not, it:
   - Sounds its own buzzer/LED (a different pattern than its own-alert sound,
     so the wearer knows it's about a teammate, not themselves)
   - Increments the hop counter by 1
   - Waits a tiny random delay (10–50ms) to avoid colliding with any other
     node relaying the same message at the same instant
   - Re-broadcasts the packet

6. **This repeats outward, node by node, based purely on physical radio
   range** — not on any pre-programmed order. Whoever happens to be close
   enough to hear it, relays it onward. This is exactly the B→C, C→F
   behavior you described.

7. **Duplicate suppression (the message ID cache) is what stops this from
   looping forever.** Once a node has relayed a specific alert once, it will
   never relay that same alert again — even if it hears it bounce back from
   a neighbor a second later.

8. **Multiple simultaneous alerts are handled independently.** If soldier D
   goes down while soldier B's alert is still spreading, D's node generates
   its own alert with its own unique message ID completely independently.
   Both alerts flood through the mesh at the same time, tracked separately
   by every node.

## 2. Why sensor fusion specifically solves your "resting soldier" concern

| Situation | Motion sensor says | Heart rate sensor says | Result |
|---|---|---|---|
| Soldier resting/hiding, fine | Still for a while | Normal | **No alert** ✅ |
| Soldier fell, but just dazed, HR fine | Fall detected | Normal | **No alert** (waits — correctly cautious) |
| Soldier unconscious from blood loss | Still for a while | Abnormally low | **Alert triggered** ✅ |
| Soldier had cardiac event mid-fall | Fall detected | Abnormal | **Alert triggered immediately** ✅ |

This table is worth having ready for Q&A — it's the clearest way to show a
judge that you specifically solved the false-alarm problem, not just bolted
two sensors together.

## 3. Why the radio "range" trick matters for your demo

In real deployment, nRF24L01+PA+LNA modules can reach several hundred meters.
On a demo table, everything is a few centimeters apart, so normally every
node would hear every other node directly — you wouldn't be able to actually
*show* multi-hop relaying happening.

Setting `RF24_PA_LOW` in the code artificially shrinks the effective range
down to roughly tabletop distance. Combined with physically spacing your 6
boards out a bit (e.g., B and C close together, C and F close together, but
B and F on opposite ends of the table), you can visibly demonstrate that an
alert from B genuinely has to hop through C to reach F — a strong, concrete
demo moment for judges, not just a claim.

## 4. What to say if asked "what happens if two nodes transmit at the exact
   same instant?"

The nRF24L01 supports auto-acknowledgment: when a node sends a packet, it
expects a small acknowledgment signal back. If two transmissions collide and
the packet arrives corrupted, no acknowledgment is received, and the sending
node automatically retries after a short backoff — built into the radio
hardware itself, not something you have to code manually. The random jitter
delay before every relay (10–50ms) also makes exact-instant collisions rare
in the first place.

