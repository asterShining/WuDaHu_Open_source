import queue
import threading
from pathlib import Path

import av
import cv2
import rclpy
from rclpy.node import Node

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None


class CustomByteBlockDecoderNode(Node):
    CHUNK_BYTES = 300
    HEADER_BYTES = 10
    PAYLOAD_MAX_BYTES = 288
    FLAG_STREAM_RESET = 0x01

    def __init__(self):
        super().__init__('custom_byte_block_decoder')

        self.declare_parameter('broker_host', '192.168.12.1')
        self.declare_parameter('broker_port', 3333)
        self.declare_parameter('mqtt_topic', 'CustomByteBlock')
        self.declare_parameter('client_id', 'doorlock_decoder')
        self.declare_parameter('display', True)
        self.declare_parameter('width', 300)
        self.declare_parameter('height', 300)
        self.declare_parameter('display_scale', 2)
        self.declare_parameter('crosshair_offset_x', 0)
        self.declare_parameter('crosshair_offset_y', 0)
        self.declare_parameter('crosshair_width', 2)
        self.declare_parameter('debug_dump_enable', False)
        self.declare_parameter('debug_dump_every_n_frames', 20)
        self.declare_parameter('debug_dump_save_decoder', True)
        self.declare_parameter('debug_dump_dir', 'sniper_debug_imgs')

        self.broker_host = str(self.get_parameter('broker_host').value)
        self.broker_port = int(self.get_parameter('broker_port').value)
        self.mqtt_topic = str(self.get_parameter('mqtt_topic').value)
        self.client_id = str(self.get_parameter('client_id').value)
        self.display = bool(self.get_parameter('display').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.display_scale = max(1, int(self.get_parameter('display_scale').value))
        self.display_width = self.width * self.display_scale
        self.display_height = self.height * self.display_scale
        self.crosshair_offset_x = int(self.get_parameter('crosshair_offset_x').value)
        self.crosshair_offset_y = int(self.get_parameter('crosshair_offset_y').value)
        self.crosshair_width = max(1, int(self.get_parameter('crosshair_width').value))
        self.debug_dump_enable = bool(self.get_parameter('debug_dump_enable').value)
        self.debug_dump_every_n_frames = max(1, int(self.get_parameter('debug_dump_every_n_frames').value))
        self.debug_dump_save_decoder = bool(self.get_parameter('debug_dump_save_decoder').value)
        self.debug_dump_dir = Path(str(self.get_parameter('debug_dump_dir').value)) / 'custom_decoder'
        self.display_frame_counter = 0

        if self.debug_dump_enable and self.debug_dump_save_decoder:
            self.debug_dump_dir.mkdir(parents=True, exist_ok=True)

        self.codec = None
        self._reset_decoder(log=False, reason='startup')
        self.chunk_count = 0
        self.parsed_packet_count = 0
        self.frame_count = 0
        self.gap_count = 0
        self.reset_count = 0
        self.invalid_chunk_count = 0
        self.last_chunk_seq = None
        self.mqtt_client = None

        if self.display:
            self.frame_queue = queue.Queue(maxsize=3)
            self.display_thread = threading.Thread(target=self._display_loop, daemon=True)
            self.display_thread.start()

        self._start_mqtt_client()
        self.get_logger().info(
            f'CustomByteBlock decoder started: mqtt://{self.broker_host}:{self.broker_port}/{self.mqtt_topic}'
        )

    def _start_mqtt_client(self):
        if mqtt is None:
            raise RuntimeError(
                'paho-mqtt is not installed. Install python3-paho-mqtt or pip install paho-mqtt.'
            )

        try:
            self.mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=self.client_id)
        except AttributeError:
            self.mqtt_client = mqtt.Client(client_id=self.client_id)

        if hasattr(self.mqtt_client, 'reconnect_delay_set'):
            self.mqtt_client.reconnect_delay_set(min_delay=1, max_delay=5)

        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_disconnect = self._on_disconnect
        self.mqtt_client.on_message = self._on_message
        self.mqtt_client.connect_async(self.broker_host, self.broker_port, keepalive=30)
        self.mqtt_client.loop_start()

    def _reset_decoder(self, *, log=True, reason=''):
        self.codec = av.CodecContext.create('h264', 'r')
        self.codec.thread_type = 'FRAME'
        low_delay_flag = getattr(av.codec.context.Flags, 'LOW_DELAY', None)
        if low_delay_flag is None:
            low_delay_flag = getattr(av.codec.context.Flags, 'low_delay', None)
        if low_delay_flag is not None:
            self.codec.flags |= low_delay_flag
        if log:
            self.get_logger().warn(f'Reset decoder ({reason})')

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        code = getattr(reason_code, 'value', reason_code)
        if code == 0:
            client.subscribe(self.mqtt_topic, qos=0)
            self.get_logger().info(f'MQTT connected, subscribed to {self.mqtt_topic}')
        else:
            self.get_logger().error(f'MQTT connect failed: {code}')

    def _on_disconnect(self, client, userdata, *args):
        code = 0
        if len(args) >= 2:
            code = getattr(args[1], 'value', args[1])
        elif len(args) == 1:
            code = getattr(args[0], 'value', args[0])
        self.get_logger().warn(f'MQTT disconnected: {code}')

    def _on_message(self, client, userdata, msg):
        try:
            chunk = self._extract_custom_data_field(msg.payload)
            self._handle_chunk(chunk)
        except Exception as ex:
            self.invalid_chunk_count += 1
            if self.invalid_chunk_count <= 5 or self.invalid_chunk_count % 50 == 0:
                self.get_logger().warn(f'Invalid CustomByteBlock payload: {ex}')

    @staticmethod
    def _decode_varint(buf, offset):
        value = 0
        shift = 0
        while True:
            if offset >= len(buf):
                raise ValueError('truncated varint')
            byte = buf[offset]
            offset += 1
            value |= (byte & 0x7F) << shift
            if (byte & 0x80) == 0:
                return value, offset
            shift += 7
            if shift >= 64:
                raise ValueError('varint too long')

    @classmethod
    def _extract_custom_data_field(cls, payload):
        offset = 0
        while offset < len(payload):
            key, offset = cls._decode_varint(payload, offset)
            field_number = key >> 3
            wire_type = key & 0x07

            if wire_type == 0:
                _, offset = cls._decode_varint(payload, offset)
                continue

            if wire_type == 1:
                offset += 8
                continue

            if wire_type == 5:
                offset += 4
                continue

            if wire_type != 2:
                raise ValueError(f'unsupported wire type {wire_type}')

            size, offset = cls._decode_varint(payload, offset)
            end = offset + size
            if end > len(payload):
                raise ValueError('length-delimited field overrun')
            value = payload[offset:end]
            offset = end
            if field_number == 1:
                return value

        raise ValueError('bytes field #1 not found')

    @staticmethod
    def _crc16_ccitt(data):
        crc = 0xFFFF
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if (crc & 0x0001) != 0:
                    crc = (crc >> 1) ^ 0x8408
                else:
                    crc >>= 1
        return crc & 0xFFFF

    @classmethod
    def _parse_chunk(cls, chunk):
        if len(chunk) != cls.CHUNK_BYTES:
            raise ValueError(f'expected {cls.CHUNK_BYTES} bytes, got {len(chunk)}')
        if chunk[0] != 0x44 or chunk[1] != 0x4C or chunk[2] != 0x01:
            raise ValueError('invalid inner header')

        payload_len = chunk[8] | (chunk[9] << 8)
        if payload_len > cls.PAYLOAD_MAX_BYTES:
            raise ValueError(f'invalid payload_len={payload_len}')

        crc_expected = chunk[298] | (chunk[299] << 8)
        crc_actual = cls._crc16_ccitt(chunk[:298])
        if crc_expected != crc_actual:
            raise ValueError('crc mismatch')

        flags = chunk[3]
        chunk_seq = (
            chunk[4]
            | (chunk[5] << 8)
            | (chunk[6] << 16)
            | (chunk[7] << 24)
        )
        payload = chunk[cls.HEADER_BYTES:cls.HEADER_BYTES + payload_len]
        return flags, chunk_seq, payload

    def _handle_chunk(self, chunk):
        self.chunk_count += 1
        flags, chunk_seq, payload = self._parse_chunk(chunk)

        expect_reset = False
        if (flags & self.FLAG_STREAM_RESET) != 0:
            expect_reset = True

        if self.last_chunk_seq is not None:
            expected_seq = (self.last_chunk_seq + 1) & 0xFFFFFFFF
            if chunk_seq != expected_seq:
                self.gap_count += 1
                expect_reset = True
                self.get_logger().warn(
                    f'Chunk gap detected: {self.last_chunk_seq} -> {chunk_seq}'
                )

        if expect_reset:
            self.reset_count += 1
            self._reset_decoder(reason='stream reset or chunk gap')

        self.last_chunk_seq = chunk_seq
        if not payload:
            return

        try:
            parsed_packets = self.codec.parse(payload)
            self.parsed_packet_count += len(parsed_packets)
            for packet in parsed_packets:
                for frame in self.codec.decode(packet):
                    self._handle_decoded_frame(frame)
        except av.AVError as ex:
            self.get_logger().debug(f'Decode error: {ex!s}')

        if self.chunk_count % 200 == 0:
            self.get_logger().info(
                f'Rx chunks={self.chunk_count} parsed_h264={self.parsed_packet_count} '
                f'decoded_frames={self.frame_count} gaps={self.gap_count} resets={self.reset_count}'
            )

    def _handle_decoded_frame(self, frame):
        if frame is None or frame.width == 0 or frame.height == 0:
            return

        img = frame.to_ndarray(format='bgr24')
        if img is None or img.size == 0:
            return

        self.frame_count += 1
        if self.display:
            try:
                self.frame_queue.put_nowait(img)
            except queue.Full:
                pass

    def _display_loop(self):
        cv2.namedWindow('CustomByteBlock Decoder', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('CustomByteBlock Decoder', self.display_width, self.display_height)

        while rclpy.ok():
            try:
                img = self.frame_queue.get(timeout=0.05)
                if img is None:
                    break
                img_disp = cv2.resize(
                    img,
                    (self.display_width, self.display_height),
                    interpolation=cv2.INTER_NEAREST,
                )
                self._draw_overlay(img_disp)
                cv2.imshow('CustomByteBlock Decoder', img_disp)
                if self.debug_dump_enable and self.debug_dump_save_decoder:
                    self.display_frame_counter += 1
                    if self.display_frame_counter % self.debug_dump_every_n_frames == 0:
                        out_path = self.debug_dump_dir / f'custom_decoder_{self.display_frame_counter:08d}.png'
                        cv2.imwrite(str(out_path), img_disp)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    rclpy.shutdown()
                    break
            except queue.Empty:
                continue
            except Exception as ex:
                self.get_logger().error(f'Display error: {ex}')
                break

        cv2.destroyAllWindows()

    def _draw_overlay(self, img):
        h, w = img.shape[:2]
        cx = max(0, min(w - 1, w // 2 + self.crosshair_offset_x))
        cy = max(0, min(h - 1, h // 2 + self.crosshair_offset_y))

        crosshair_color = (230, 190, 235)
        cv2.line(img, (0, cy), (w - 1, cy), crosshair_color, self.crosshair_width, cv2.LINE_AA)
        cv2.line(img, (cx, 0), (cx, h - 1), crosshair_color, self.crosshair_width, cv2.LINE_AA)

        center_color = (170, 255, 170)
        cv2.circle(img, (w // 2, h // 2), 24, center_color, 1, cv2.LINE_AA)

    def destroy_node(self):
        if self.mqtt_client is not None:
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()

        if self.display:
            try:
                self.frame_queue.put_nowait(None)
            except queue.Full:
                pass
            self.display_thread.join(timeout=1.0)

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CustomByteBlockDecoderNode()
        rclpy.spin(node)
    except RuntimeError as ex:
        rclpy.logging.get_logger('custom_byte_block_decoder').error(str(ex))
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
