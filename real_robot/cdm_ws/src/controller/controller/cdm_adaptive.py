#!/usr/bin/env python3
import math  
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class CDMController(Node):
    """
    Multi-brain controller for collective decision-making:
      - Reads IR sensor (/ir_sensor) as white/black.
      - Maintains dynamic internal brains with explore/disseminate FSMs.
      - Receives neighbour opinions as "<sender_id> <opinion>".
      - Publishes opinions and periodic LOG messages.
    """

    def __init__(self):
        super().__init__("cdm_adaptive")

        # Declare ROS parameters and their defaults.
        self.declare_parameter("robot_id", 6)
        self.declare_parameter("nbrain", 20)
        self.declare_parameter("timestep", 0.1)

        self.declare_parameter("ir_topic", "/ir_sensor")
        self.declare_parameter("rx_topic", "/msg_received")
        self.declare_parameter("tx_topic", "/msg_to_send")
        self.declare_parameter("disp_topic", "/msg_to_disp")

        self.declare_parameter("mET", 100.0)
        self.declare_parameter("mDT", 100.0)
        self.declare_parameter("flip_prob", 0.5)

        self.declare_parameter("confidence_alpha", 0.01)
        self.declare_parameter("confidence_limit", 0.9)
        self.declare_parameter("n_safe", 25)
        self.declare_parameter("min_brains", 2)
        self.declare_parameter("max_brains", 30)
        self.declare_parameter("cycles_before_adaptation", 2)

        self.robot_id = int(self.get_parameter("robot_id").value)
        self.nbrain = int(self.get_parameter("nbrain").value)
        self.timestep = float(self.get_parameter("timestep").value)

        self.ir_topic = str(self.get_parameter("ir_topic").value)
        self.rx_topic = str(self.get_parameter("rx_topic").value)
        self.tx_topic = str(self.get_parameter("tx_topic").value)
        self.disp_topic = str(self.get_parameter("disp_topic").value)

        self.mET = float(self.get_parameter("mET").value)
        self.mDT = float(self.get_parameter("mDT").value)
        self.flip_prob = float(self.get_parameter("flip_prob").value)

        self.confidence_alpha = float(
            self.get_parameter("confidence_alpha").value
        )
        self.confidence_limit = float(
            self.get_parameter("confidence_limit").value
        )
        self.n_safe = int(self.get_parameter("n_safe").value)
        self.min_brains = int(self.get_parameter("min_brains").value)
        self.max_brains = int(self.get_parameter("max_brains").value)
        self.cycles_before_adaptation = int(
            self.get_parameter("cycles_before_adaptation").value
        )

        if not 1 <= self.nbrain <= self.max_brains:
            raise ValueError(
                "nbrain must be between 1 and max_brains"
            )

        self.received_since_log = []

        self.ir_state = None  # True=white, False=black

        # Skip the first transition until a previous observation exists.
        self.is_last_black = None
        self.wtob_counter = 0
        self.wtow_counter = 0
        self.btob_counter = 0
        self.btow_counter = 0
        self.entropy = 0.0
        self.sample_interval = 10
        self.sample_counter = 0

        # Each brain has its own observations, opinion, and phase.
        self.whiteCM = [0] * self.nbrain
        self.blackCM = [0] * self.nbrain
        self.qualityM = [0] * self.nbrain

        start = self.robot_id % 2
        self.opinion = [
            bool((start + i) % 2) for i in range(self.nbrain)
        ]

        self.exp_state = [True] * self.nbrain
        self.state_counter = [0] * self.nbrain
        self.explore_time = [
            self._sample_explore_time() for _ in range(self.nbrain)
        ]
        self.disseminate_time = [0] * self.nbrain

        self.opinion_slots = 10
        self.op_list = [
            [(0, False) for _ in range(self.opinion_slots)]
            for _ in range(self.nbrain)
        ]
        self.op_list_index = [0] * self.nbrain

        self.cycle_complete = [0] * self.nbrain
        self.neighbor_ids = set()
        self.prev_neighbor_num = 0.0
        self.c_confidence = 0.0
        self.vi_stress = 0.0
        self.adapt_ts = 0

        # Connect ROS topics and start the control timer.
        self.pub_tx = self.create_publisher(String, self.tx_topic, 10)
        self.sub_ir = self.create_subscription(
            Bool, self.ir_topic, self._ir_cb, 10
        )
        self.sub_rx = self.create_subscription(
            String, self.rx_topic, self._rx_cb, 50
        )
        self.pub_disp = self.create_publisher(
            String, self.disp_topic, 10
        )

        self.timer = self.create_timer(self.timestep, self.control_step)

        self.get_logger().info(
            f"cdm_controller started: robot_id={self.robot_id}, "
            f"nbrain={self.nbrain}, timestep={self.timestep}s"
        )
        self.get_logger().info(
            f"IR: {self.ir_topic} | RX: {self.rx_topic} | "
            f"TX: {self.tx_topic}"
        )

    def _sample_explore_time(self) -> int:
        if self.mET <= 0:
            return 1
        return max(1, int(random.expovariate(1.0 / self.mET)))

    def _sample_disseminate_time(self, quality: float) -> int:
        # Better-supported opinions have longer mean dissemination times.
        q = max(0.0, min(1.0, quality))
        mean = max(0.001, self.mDT * q)
        return max(1, int(random.expovariate(1.0 / mean)))

    def _record_observation(self, is_black: bool):
        if self.is_last_black is not None:
            if is_black and not self.is_last_black:
                self.wtob_counter += 1
            elif is_black and self.is_last_black:
                self.btob_counter += 1
            elif not is_black and not self.is_last_black:
                self.wtow_counter += 1
            else:
                self.btow_counter += 1

        self.is_last_black = is_black

    def _calculate_conditional_entropy(self) -> float:
        # Measure transition uncertainty, weighted by the previous colour.
        total_w = self.wtob_counter + self.wtow_counter
        total_b = self.btob_counter + self.btow_counter
        total = total_w + total_b

        if total == 0:
            return 0.0

        entropy = 0.0

        if total_w > 0:
            p_w = total_w / total
            p_wb = self.wtob_counter / total_w
            p_ww = self.wtow_counter / total_w

            if p_wb > 0:
                entropy -= p_w * p_wb * math.log2(p_wb)
            if p_ww > 0:
                entropy -= p_w * p_ww * math.log2(p_ww)

        if total_b > 0:
            p_b = total_b / total
            p_bb = self.btob_counter / total_b
            p_bw = self.btow_counter / total_b

            if p_bb > 0:
                entropy -= p_b * p_bb * math.log2(p_bb)
            if p_bw > 0:
                entropy -= p_b * p_bw * math.log2(p_bw)

        return entropy

    def _reset_entropy_window(self):
        self.is_last_black = None
        self.wtob_counter = 0
        self.wtow_counter = 0
        self.btob_counter = 0
        self.btow_counter = 0

    def _add_brain(self):
        if self.nbrain >= self.max_brains:
            return

        # Initialise every state list for the new brain.
        self.opinion.append(random.random() < 0.5)
        self.exp_state.append(True)
        self.state_counter.append(0)
        self.explore_time.append(self._sample_explore_time())
        self.disseminate_time.append(0)
        self.whiteCM.append(0)
        self.blackCM.append(0)
        self.qualityM.append(0)
        self.op_list.append(
            [(0, False) for _ in range(self.opinion_slots)]
        )
        self.op_list_index.append(0)
        self.cycle_complete.append(0)
        self.nbrain += 1

    def _remove_brain(self):
        if self.nbrain <= self.min_brains:
            return

        # Remove the final brain from every state list.
        self.opinion.pop()
        self.exp_state.pop()
        self.state_counter.pop()
        self.explore_time.pop()
        self.disseminate_time.pop()
        self.whiteCM.pop()
        self.blackCM.pop()
        self.qualityM.pop()
        self.op_list.pop()
        self.op_list_index.pop()
        self.cycle_complete.pop()
        self.nbrain -= 1

    def _adapt_brain_count(self):
        self.adapt_ts += 1

        # Wait until every brain completes enough phase transitions.
        all_complete = all(
            cycle >= self.cycles_before_adaptation
            for cycle in self.cycle_complete
        )

        if not all_complete:
            return

        self.entropy = self._calculate_conditional_entropy()

        # Stop adaptation once convergence confidence reaches the limit.
        if self.c_confidence >= self.confidence_limit:
            return

        neighbor_num = len(self.neighbor_ids)

        if (
            (neighbor_num > 0 or self.prev_neighbor_num > 0)
            and self.entropy > 0
        ):
            if self.prev_neighbor_num == 0:
                self.prev_neighbor_num = float(neighbor_num)

            average_neighbors = (
                float(neighbor_num) + self.prev_neighbor_num
            ) / 2.0

            # Accumulate stress from entropy and neighbouring brain count.
            capacity = float(self.n_safe) * self.entropy
            self.vi_stress += (
                capacity - average_neighbors * self.nbrain
            ) / capacity
            self.prev_neighbor_num = average_neighbors

        # Stronger stress raises the probability; elapsed time reduces it.
        probability = 1.0 / (
            1.0
            + math.exp(-10.0 * (abs(self.vi_stress) - 0.5))
        )
        probability *= math.exp(-float(self.adapt_ts) / 5000.0)

        if random.random() < probability:
            if self.vi_stress > 0.0:
                old_nbrain = self.nbrain
                self._add_brain()
                if self.nbrain != old_nbrain:
                    self.vi_stress = 0.0

            elif self.vi_stress < 0.0:
                old_nbrain = self.nbrain
                self._remove_brain()
                if self.nbrain != old_nbrain:
                    self.vi_stress = 0.0

        self.get_logger().info(
            f"Entropy={self.entropy:.4f} | "
            f"W->W={self.wtow_counter} | "
            f"W->B={self.wtob_counter} | "
            f"B->W={self.btow_counter} | "
            f"B->B={self.btob_counter} | "
            f"Neighbor={neighbor_num} | "
            f"Stress={self.vi_stress:.4f} | "
            f"Prob={probability:.3f} | "
            f"Brains={self.nbrain}"
        )

        # Reset phase and neighbour tracking; retain transition history.
        self.cycle_complete = [0] * self.nbrain
        self.neighbor_ids.clear()

    def _ir_cb(self, msg: Bool):
        self.ir_state = bool(msg.data)

    def _rx_cb(self, msg: String):
        """
        Incoming message format: "<sender_id> <opinion>"
          - sender_id: int
          - opinion: 0/1
        """
        txt = msg.data.strip()
        parts = txt.split()
        if len(parts) < 2:
            return

        try:
            sender_id = int(parts[0])
            op = 1 if int(parts[1]) != 0 else 0
        except (TypeError, ValueError):
            return

        self.received_since_log.append((sender_id, op))

        self.neighbor_ids.add(sender_id)

        # Smooth confidence using agreement with the local majority.
        count1 = sum(1 for value in self.opinion if value)
        count0 = self.nbrain - count1
        majority = 1 if count1 > count0 else 0

        if majority == op:
            self.c_confidence = (
                (1.0 - self.confidence_alpha) * self.c_confidence
                + self.confidence_alpha
            )
        else:
            self.c_confidence = (
                (1.0 - self.confidence_alpha) * self.c_confidence
            )

        # Update known senders or replace one of the two stored opinions.
        opinions_to_keep = 2
        for iB in range(self.nbrain):
            updated = False

            for slot in range(opinions_to_keep):
                if self.op_list[iB][slot][0] == sender_id:
                    self.op_list[iB][slot] = (sender_id, op)
                    updated = True
                    break

            if not updated:
                idx = self.op_list_index[iB]
                self.op_list[iB][idx] = (sender_id, op)
                self.op_list_index[iB] = (
                    idx + 1
                ) % opinions_to_keep

    def control_step(self):
        if self.ir_state is None:
            return

        is_black = not self.ir_state

        # Sample colour transitions at the configured interval.
        self.sample_counter += 1
        if self.sample_counter >= self.sample_interval:
            self._record_observation(is_black)
            self.sample_counter = 0

        for iB in range(self.nbrain):
            if is_black:
                self.blackCM[iB] += 1
            else:
                self.whiteCM[iB] += 1

        # Advance each brain's exploration or dissemination phase.
        for iB in range(self.nbrain):
            self.state_counter[iB] += 1

            if self.exp_state[iB]:
                if self.state_counter[iB] > self.explore_time[iB]:
                    w = self.whiteCM[iB]
                    b = self.blackCM[iB]
                    denom = max(1, w + b)

                    # Quality is the fraction supporting the current opinion.
                    if self.opinion[iB]:
                        quality = float(w) / float(denom)
                    else:
                        quality = float(b) / float(denom)

                    self.qualityM[iB] = max(
                        0, min(100, int(quality * 100))
                    )
                    self.disseminate_time[iB] = (
                        self._sample_disseminate_time(quality)
                    )

                    self.state_counter[iB] = 0
                    self.whiteCM[iB] = 0
                    self.blackCM[iB] = 0
                    self.exp_state[iB] = False
                    self.cycle_complete[iB] += 1

            else:
                if (
                    self.state_counter[iB]
                    > self.disseminate_time[iB]
                ):
                    a_id, a_op = self.op_list[iB][0]
                    b_id, b_op = self.op_list[iB][1]
                    self_op = 1 if self.opinion[iB] else 0

                    # Choose between two neighbours and the brain's own opinion.
                    if a_id != 0 and b_id != 0:
                        selector = random.randint(0, 2)
                        if selector == 0:
                            self.opinion[iB] = bool(a_op)
                        elif selector == 1:
                            self.opinion[iB] = bool(b_op)
                        else:
                            self.opinion[iB] = bool(self_op)

                    elif a_id != 0:
                        if (
                            a_op != self_op
                            and random.random() < self.flip_prob
                        ):
                            self.opinion[iB] = bool(a_op)

                    # Clear received opinions and restart exploration.
                    slot_count = len(self.op_list[iB])
                    self.op_list[iB] = [
                        (0, False) for _ in range(slot_count)
                    ]
                    self.op_list_index[iB] = 0

                    self.state_counter[iB] = 0
                    self.explore_time[iB] = (
                        self._sample_explore_time()
                    )
                    self.exp_state[iB] = True

                    self.cycle_complete[iB] += 1

        # Broadcast one randomly selected disseminating brain's opinion.
        diss_indices = [
            i for i in range(self.nbrain)
            if not self.exp_state[i]
        ]

        if diss_indices:
            ix = random.choice(diss_indices)
            op = 1 if self.opinion[ix] else 0
            out = f"{self.robot_id} {op}"
            self.pub_tx.publish(String(data=out))
            op_log = op
        else:
            op_log = 9

        self._adapt_brain_count()

        brains_str = ",".join(
            (
                f"({1 if self.opinion[iB] else 0},"
                f"{1 if self.exp_state[iB] else 0},"
                f"{self.qualityM[iB]:.3f},"
                f"{self.state_counter[iB]})"
            )
            for iB in range(self.nbrain)
        )

        rx_str = ",".join(
            f"({sender_id},{received_op})"
            for sender_id, received_op in self.received_since_log
        )
        if not rx_str:
            rx_str = "NONE"

        # Publish brain states, received opinions, and adaptation statistics.
        log_msg = (
            f"LOG {self.robot_id} {op_log} {brains_str} "
            f"RX {rx_str} "
            f"CONF {len(self.neighbor_ids)} "
            f"ENT {self.entropy:.4f} "
            f"VIS {self.vi_stress:.4f} "
            f"NB {self.nbrain}"
        )
        self.pub_tx.publish(String(data=log_msg))
        self.received_since_log.clear()

        count_ones = sum(1 for value in self.opinion if value)
        percentage = int((count_ones / self.nbrain) * 100)
        self.pub_disp.publish(String(data=str(percentage)))


def main():
    rclpy.init()
    node = CDMController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()