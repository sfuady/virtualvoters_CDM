#!/usr/bin/env python3
import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class CDMController(Node):
    """
    Multi-brain controller for collective decision-making:
      - Reads IR sensor (/ir_sensor) as white/black.
      - Maintains nbrain internal identities with explore/disseminate FSM.
      - Receives neighbor opinions from /msg_received as "<sender_id> <opinion>".
      - Publishes to /msg_to_send as "<robot_id> <selected_opinion>".
    """

    def __init__(self):
        super().__init__("cdm_controller")

        # ---------------- Parameters ----------------
        self.declare_parameter("robot_id", 6)
        self.declare_parameter("nbrain", 20)
        self.declare_parameter("timestep", 0.1)

        self.declare_parameter("ir_topic", "/ir_sensor")
        self.declare_parameter("rx_topic", "/msg_received")
        self.declare_parameter("tx_topic", "/msg_to_send")
        self.declare_parameter("disp_topic", "/msg_to_disp")

        # Timing: exponential distributions 
        self.declare_parameter("mET", 100.0)   # mean exploration time
        self.declare_parameter("mDT", 100.0)   # mean dissemination time (scaled by quality)

        # Probability
        self.declare_parameter("flip_prob", 0.5)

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

        # Messages received since the previous log
        self.received_since_log = []

        # ---------------- IR state ----------------
        self.ir_state = None  # latest Bool from /ir_sensor (True=white)

        # ---------------- Multi-brain state ----------------
        # Counters
        self.whiteCM = [0] * self.nbrain
        self.blackCM = [0] * self.nbrain

        self.qualityM = [0] * self.nbrain   # integer 0–100
        opLog = 9


        # Opinion per brain (bool), initialized to alternating 0/1 based on robot_id to create 50/50 split in the population
        start = self.robot_id % 2   # start with 0 if even, 1 if odd
        self.opinion = [bool((start + i) % 2) for i in range(self.nbrain)]


        # Explore/disseminate FSM
        self.exp_state = [True] * self.nbrain
        self.state_counter = [0] * self.nbrain
        self.explore_time = [self._sample_explore_time() for _ in range(self.nbrain)]
        self.disseminate_time = [0] * self.nbrain

        # For each brain: store up to K neighbor entries (sender_id, opinion_0or1)
        K = 10
        self.op_list = [[(0, False) for _ in range(K)] for _ in range(self.nbrain)]
        self.op_list_index = [0 for _ in range(self.nbrain)]

        # ---------------- ROS I/O ----------------
        self.pub_tx = self.create_publisher(String, self.tx_topic, 10)
        self.sub_ir = self.create_subscription(Bool, self.ir_topic, self._ir_cb, 10)
        self.sub_rx = self.create_subscription(String, self.rx_topic, self._rx_cb, 50)
        self.pub_disp = self.create_publisher(String, self.disp_topic, 10)


        # Control step timer
        self.timer = self.create_timer(self.timestep, self.control_step)

        self.get_logger().info(
            f"cdm_controller started: robot_id={self.robot_id}, nbrain={self.nbrain}, timestep={self.timestep}s"
        )
        self.get_logger().info(f"IR: {self.ir_topic} | RX: {self.rx_topic} | TX: {self.tx_topic}")

    # ---------------- Sampling helpers ----------------
    def _sample_explore_time(self) -> int:
        if self.mET <= 0:
            return 1
        return max(1, int(random.expovariate(1.0 / self.mET)))

    def _sample_disseminate_time(self, quality: float) -> int:
        q = max(0.0, min(1.0, quality))
        mean = max(0.001, self.mDT * q)
        return max(1, int(random.expovariate(1.0 / mean)))

    # ---------------- Callbacks ----------------
    def _ir_cb(self, msg: Bool):
        self.ir_state = bool(msg.data)  # True=white, False=black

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
        except Exception:
            return

        # Record every received message
        self.received_since_log.append((sender_id, op))

        # # Update opinion list for each brain
        # for iB in range(self.nbrain):
        #     updated = False
        #     for slot in range(2):
        #         if self.op_list[iB][slot][0] == sender_id:
        #             self.op_list[iB][slot] = (sender_id, op)
        #             updated = True
        #             break

        #     if not updated:
        #         idx = self.op_list_index[iB]  # 0 or 1
        #         self.op_list[iB][idx] = (sender_id, op)
        #         self.op_list_index[iB] = 1 - self.op_list_index[iB]  # toggle

        K = 2  # number of opinions to keep per brain
        # Update opinion list for each brain
        for iB in range(self.nbrain):
            updated = False

            # If sender already exists in the list, overwrite their stored opinion
            for slot in range(K):
                if self.op_list[iB][slot][0] == sender_id:
                    self.op_list[iB][slot] = (sender_id, op)
                    updated = True
                    break

            if not updated:
                idx = self.op_list_index[iB]          # 0..K-1
                self.op_list[iB][idx] = (sender_id, op)
                self.op_list_index[iB] = (idx + 1) % K

    # ---------------- Main control step ----------------
    def control_step(self):
        # Need IR data first
        if self.ir_state is None:
            return

        is_black = not self.ir_state

        # Update counters for every brain each timestep
        for iB in range(self.nbrain):
            if is_black:
                self.blackCM[iB] += 1
            else:
                self.whiteCM[iB] += 1

        # Update FSM for each brain
        for iB in range(self.nbrain):
            self.state_counter[iB] += 1

            if self.exp_state[iB]:
                # exploration
                if self.state_counter[iB] > self.explore_time[iB]:
                    w = self.whiteCM[iB]
                    b = self.blackCM[iB]
                    denom = max(1, w + b)

                    # quality depends on current opinion
                    if self.opinion[iB]:  # opinion white
                        quality = float(w) / float(denom)
                    else:                 # opinion black
                        quality = float(b) / float(denom)

                    
                    self.qualityM[iB] = max(0, min(100, int(quality * 100)))   # 0–100 integer

                    self.disseminate_time[iB] = self._sample_disseminate_time(quality)

                    # reset counters
                    self.state_counter[iB] = 0
                    self.whiteCM[iB] = 0
                    self.blackCM[iB] = 0

                    # switch to dissemination
                    self.exp_state[iB] = False

            else:
                # dissemination
                if self.state_counter[iB] > self.disseminate_time[iB]:
                    # decide opinion using neighbor list + self

                    # neighbor slots
                    a_id, a_op = self.op_list[iB][0]
                    b_id, b_op = self.op_list[iB][1]
                    self_op = 1 if self.opinion[iB] else 0

                    #voter model
                    if a_id != 0 and b_id != 0:
                        # choose from {neighbor0, neighbor1, self} uniformly
                        selector = random.randint(0, 2)
                        if selector == 0:
                            self.opinion[iB] = bool(a_op)
                        elif selector == 1:
                            self.opinion[iB] = bool(b_op)
                        else:
                            self.opinion[iB] = bool(self_op)

                    elif a_id != 0:
                        # one neighbor case
                        if a_op != self_op and random.random() < self.flip_prob:
                            self.opinion[iB] = bool(a_op)

                    # reset opinion list for this brain
                    K = len(self.op_list[iB])  # auto-detect size
                    self.op_list[iB] = [(0, 0) for _ in range(K)]
                    self.op_list_index[iB] = 0

                    # reset timing and return to exploration
                    self.state_counter[iB] = 0
                    self.explore_time[iB] = self._sample_explore_time()
                    self.exp_state[iB] = True

        # ---- Communication: pick disseminating opinion and transmit ----
        ## voter/random
        diss_indices = [i for i in range(self.nbrain) if not self.exp_state[i]]
        if diss_indices:
            ix = random.choice(diss_indices)
            op = 1 if self.opinion[ix] else 0

            out = f"{self.robot_id} {op}"
            self.pub_tx.publish(String(data=out))
            # self.get_logger().info(f"TX: {out}")  
            opLog = op
        else: opLog = 9


        # Message 2:
        # Format example:
        # LOG rid=6 op=1 brains=[(1,0,0.62,17),(0,1,0.31,4),...] received=[(3,1),(5,0),...]
        brains_str = ",".join(
            f"({1 if self.opinion[iB] else 0},{1 if self.exp_state[iB] else 0},{self.qualityM[iB]:.3f},{self.state_counter[iB]})"
            for iB in range(self.nbrain)
        )

        # add received messages since last log
        rx_str = ",".join(
            f"({sender_id},{op})"
            for sender_id, op in self.received_since_log
        )

        if not rx_str:
            rx_str = "NONE"

        log_msg = f"LOG {self.robot_id} {opLog} {brains_str} RX {rx_str}"
        self.pub_tx.publish(String(data=log_msg))

        # clear received messages for next log
        self.received_since_log.clear()

        # ---- Display message: percentage of opinion == 1 ----
        count_ones = sum(1 for iB in range(self.nbrain) if self.opinion[iB])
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


