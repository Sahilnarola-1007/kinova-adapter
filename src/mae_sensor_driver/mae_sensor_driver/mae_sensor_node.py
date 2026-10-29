#!/usr/bin/env python3
"""
mae_sensor_node.py — ROS2 lifecycle driver for MAE SensuReal F/T sensor.

Architecture:
  MAE sensor (UDP) → this node → /wrench_raw (WrenchStamped) → admittance_node (C++)

This node is a thin driver. It does ONE job: read F/T data from the MAE
sensor over UDP and republish it as a ROS2 WrenchStamped message. All
filtering, gravity compensation, and control math live in the C++
admittance node — not here.

Lifecycle transitions:
  on_configure:  Create UDP connection, declare parameters, create publisher.
  on_activate:   Optionally tare (BIAS_SET), start streaming, begin publish loop.
  on_deactivate: Stop stream (STREAM_STOP), disconnect sensor.
  on_cleanup:    Release all resources.
  on_shutdown:   Emergency stop stream + disconnect.

Parameters
----------
  sensor_ip           (string)  — Splitter IP address         [default: 192.168.1.11]
  sensor_port         (int)     — Splitter UDP port            [default: 10547]
  sampling_period_us  (int)     — Sensor sample period in µs   [default: 1000 → 1kHz]
  publish_rate_hz     (double)  — How often to publish to ROS  [default: 1000.0]
  auto_bias           (bool)    — Tare on activate?            [default: true]
  frame_id            (string)  — TF frame for wrench msgs     [default: sensor_frame]

Services:
  ~/tare   (std_srvs/Trigger)  — Re-tare the sensor at current orientation.

Author:  Sahil Narola
Date:    May 2026

"""

import threading

from geometry_msgs.msg import WrenchStamped
import mae_fts_sdk as mae
import rclpy
from rclpy.lifecycle import Node as LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class MaeSensorNode(LifecycleNode):
    """ROS2 lifecycle node that streams from the MAE SensuReal F/T sensor."""

    def __init__(self):
        super().__init__('mae_sensor_node')
        self.get_logger().info('MaeSensorNode created (UNCONFIGURED).')

        # These are set in on_configure
        self._comm = None           # mae UdpCommunication handle
        self._publisher = None      # WrenchStamped publisher
        self._tare_srv = None       # ~/tare service
        self._stream_thread = None  # background thread reading UDP packets
        self._streaming = False     # flag to stop the stream thread

    # ================================================================
    # Lifecycle: on_configure
    #
    # What happens here:
    #   1. Declare all ROS2 parameters (sensor_ip, port, rates, etc.)
    #   2. Create the UDP communication object (but don't connect yet)
    #   3. Create the WrenchStamped publisher
    #   4. Create the ~/tare service
    #
    # What does NOT happen here:
    #   - No connecting to the sensor (that's on_activate)
    #   - No streaming (that's on_activate)
    # ================================================================
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Configuring...')

        # --- 1. Declare parameters ---
        self.declare_parameter('sensor_ip', '192.168.1.11')
        self.declare_parameter('sensor_port', 10547)
        self.declare_parameter('sampling_period_us', 1000)   # 1kHz
        self.declare_parameter('publish_rate_hz', 1000.0)
        self.declare_parameter('auto_bias', True)
        self.declare_parameter('frame_id', 'sensor_frame')

        # --- 2. Create UDP communication object ---
        ip = self.get_parameter('sensor_ip').value
        port = self.get_parameter('sensor_port').value

        try:
            self._comm = mae.UdpCommunication(
                ip_address=ip, port=port, timeout_sec=2
            )
            self.get_logger().info(f'UDP target: {ip}:{port}')
        except Exception as e:
            self.get_logger().error(f'Failed to create UdpCommunication: {e}')
            return TransitionCallbackReturn.FAILURE

        # --- 3. Create publisher ---
        # Use SensorDataQoS-like profile: reliable, volatile, depth 5.
        # The admittance node only needs the LATEST reading, so a small
        # queue is fine — old messages are useless in a control loop.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=5,
        )
        self._publisher = self.create_publisher(
            WrenchStamped, 'wrench_raw', qos
        )

        # --- 4. Create tare service ---
        self._tare_srv = self.create_service(
            Trigger, '~/tare', self._tare_callback
        )

        self.get_logger().info('Configured successfully.')
        return TransitionCallbackReturn.SUCCESS

    # ================================================================
    # Lifecycle: on_activate
    #
    # What happens here:
    #   1. Connect to the sensor (UDP)
    #   2. Set the sampling period
    #   3. Optionally tare (BIAS_SET)
    #   4. Start streaming (STREAM_FT_START with count=0 → continuous)
    #   5. Spin up a background thread that reads packets and publishes
    #
    # Why a background thread instead of a ROS timer?
    #   The MAE SDK's waits_response_bytes() is a BLOCKING call — it
    #   blocks until the next UDP packet arrives. If we put this in a
    #   ROS timer callback, we'd block the executor and starve other
    #   callbacks (services, parameter updates). A dedicated thread
    #   reads as fast as the sensor sends, and the ROS executor stays
    #   responsive.
    # ================================================================
    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Activating...')

        # --- 1. Connect ---
        try:
            self._comm.connect()
            self.get_logger().info('Connected to MAE sensor.')
        except Exception as e:
            self.get_logger().error(f'Connection failed: {e}')
            return TransitionCallbackReturn.FAILURE

        # --- 2. Set sampling period ---
        period_us = self.get_parameter('sampling_period_us').value
        try:
            self._comm.send_request(
                mae.FtsCommand.SAMPLING_PERIOD_SET, period_us
            )
            freq = 1_000_000.0 / period_us
            self.get_logger().info(
                f'Sampling period: {period_us} us ({freq:.0f} Hz)'
            )
        except Exception as e:
            self.get_logger().warn(f'Could not set sampling period: {e}')

        # --- 3. Optionally tare ---
        if self.get_parameter('auto_bias').value:
            self._do_tare()

        # --- 4 & 5. Start streaming + background thread ---
        self._streaming = True
        self._stream_thread = threading.Thread(
            target=self._stream_loop, daemon=True
        )
        self._stream_thread.start()

        self.get_logger().info('Activated — streaming F/T data.')
        return super().on_activate(state)

    # ================================================================
    # Lifecycle: on_deactivate
    #
    # What happens here:
    #   1. Signal the stream thread to stop
    #   2. Send STREAM_STOP to the sensor
    #   3. Wait for the thread to join
    #   4. Disconnect UDP
    #
    # Important: STREAM_STOP must always be sent. If the sensor is left
    # streaming and you disconnect, the splitter keeps blasting UDP
    # packets into the void — and the next connection will see stale
    # data on the socket.
    # ================================================================
    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Deactivating...')

        # Stop stream thread
        self._streaming = False
        if self._stream_thread is not None:
            self._stream_thread.join(timeout=3.0)
            self._stream_thread = None

        # Stop sensor stream + disconnect
        try:
            self._comm.send_request(mae.FtsCommand.STREAM_STOP)
            self.get_logger().info('STREAM_STOP sent.')
        except Exception as e:
            self.get_logger().warn(f'STREAM_STOP failed: {e}')

        try:
            self._comm.disconnect()
            self.get_logger().info('Disconnected from sensor.')
        except Exception as e:
            self.get_logger().warn(f'Disconnect failed: {e}')

        return super().on_deactivate(state)

    # ================================================================
    # Lifecycle: on_cleanup
    #
    # Release all resources. After this, the node is back to
    # UNCONFIGURED and can be re-configured with different parameters.
    # ================================================================
    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Cleaning up...')
        self._comm = None
        self._publisher = None
        self._tare_srv = None
        return TransitionCallbackReturn.SUCCESS

    # ================================================================
    # Lifecycle: on_shutdown
    #
    # Emergency cleanup. Same as deactivate + cleanup, but more
    # aggressive — we don't wait long for the thread.
    # ================================================================
    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info('Shutting down...')
        self._streaming = False

        if self._comm is not None:
            try:
                self._comm.send_request(mae.FtsCommand.STREAM_STOP)
            except Exception:
                pass
            try:
                self._comm.disconnect()
            except Exception:
                pass

        self._comm = None
        self._publisher = None
        return TransitionCallbackReturn.SUCCESS

    # ================================================================
    # _stream_loop — runs in a background thread
    #
    # This is the hot loop. It does three things:
    #   1. Send STREAM_FT_START (continuous mode, count=0)
    #   2. Block on waits_response_bytes() for each packet
    #   3. Pack into WrenchStamped and publish
    #
    # The loop runs at whatever rate the sensor is configured to
    # (default 1kHz). The publish_rate_hz parameter controls how many
    # of those readings actually get published — we skip intermediate
    # samples to avoid flooding the ROS network if the sensor runs
    # much faster than the control loop needs.
    # ================================================================
    def _stream_loop(self):
        frame_id = self.get_parameter('frame_id').value
        publish_rate = self.get_parameter('publish_rate_hz').value
        period_us = self.get_parameter('sampling_period_us').value
        sensor_rate = 1_000_000.0 / period_us

        # How many sensor samples to skip between publishes.
        # E.g. sensor at 1000Hz, publish at 500Hz → skip every other sample.
        skip = max(1, int(sensor_rate / publish_rate))

        response_type = mae.FTS_COMMAND_RESPONSE[mae.FtsCommand.STREAM_FT_START]

        try:
            self._comm.send_request(mae.FtsCommand.STREAM_FT_START, 0)
        except Exception as e:
            self.get_logger().error(f'Failed to start stream: {e}')
            self._streaming = False
            return

        sample_count = 0

        while self._streaming:
            try:
                raw_bytes = self._comm.waits_response_bytes()
                if raw_bytes is None:
                    continue
                t_rx = self.get_clock().now()  # noqa: F841

                sample_count += 1

                # Skip samples to match desired publish rate
                if sample_count % skip != 0:
                    continue

                # Parse the response
                r = response_type(raw_bytes)

                # Sensor frame -> tool frame. The MAE sensor is mounted rotated -90 deg
                # about z relative to the tool frame (Kinova interface module frame):
                # sensor +x = tool -y, sensor +y = tool +x. Verified by hand presses.
                fx_tool = r.fy
                fy_tool = -r.fx
                fz_tool = r.fz

                tx_tool = r.ty
                ty_tool = -r.tx
                tz_tool = r.tz

                # Build and publish WrenchStamped
                msg = WrenchStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = frame_id
                msg.wrench.force.x = fx_tool
                msg.wrench.force.y = fy_tool
                msg.wrench.force.z = fz_tool
                msg.wrench.torque.x = tx_tool
                msg.wrench.torque.y = ty_tool
                msg.wrench.torque.z = tz_tool

                self._publisher.publish(msg)

            except Exception as e:
                if self._streaming:  # only log if we didn't intentionally stop
                    self.get_logger().warning(
                        f'Stream read error: {e}',
                        throttle_duration_sec=2.0,
                    )

        self.get_logger().info('Stream loop exited.')

    # ================================================================
    # _do_tare — send BIAS_SET to zero the sensor
    # ================================================================
    def _do_tare(self):
        try:
            self._comm.send_request(mae.FtsCommand.BIAS_SET)
            self.get_logger().info('Sensor tared (BIAS_SET).')
        except Exception as e:
            self.get_logger().warn(f'Tare failed: {e}')

    # ================================================================
    # _tare_callback — ROS service handler for ~/tare
    #
    # Allows re-taring at runtime without restarting the node.
    # The admittance node calls this after moving the arm to a known
    # pose. The sensor must be streaming for this to work (bias is
    # captured from the live reading).
    # ================================================================
    def _tare_callback(self, request, response):
        self._do_tare()
        response.success = True
        response.message = 'Sensor tared.'
        return response


# ====================================================================
# Entry point
# ====================================================================
def main(args=None):
    rclpy.init(args=args)
    node = MaeSensorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
