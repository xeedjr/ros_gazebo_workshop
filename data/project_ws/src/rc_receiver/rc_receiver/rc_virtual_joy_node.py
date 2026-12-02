import threading
import tkinter as tk

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Joy
import rclpy


PUBLISH_PERIOD_MS = 20  # 50 Hz, like a real stick


class VirtualJoyNode(Node):
    """Publishes sensor_msgs/Joy on /joy with the Radiomaster TX12 axis layout
    expected by rc_joy_tx12_node:
      axes[0]=roll  axes[1]=pitch  axes[2]=throttle  axes[3]=yaw
      axes[4]=switchE  axes[5]=switchB  axes[6]=switchC
      buttons[0]=buttonA  buttons[1]=buttonD
    """

    def __init__(self):
        super().__init__('virtual_joy_node')
        self.joy_publisher = self.create_publisher(Joy, '/joy', 10)
        self.values = {
            'roll': 0.0,
            'pitch': 0.0,
            'throttle': 0.0,
            'yaw': 0.0,
            'switch_b': False,
            'switch_c': False,
            'switch_e': False,
            'button_a': False,
            'button_d': False,
        }
        self.publish_enabled = True

    def publish_joy(self):
        if not self.publish_enabled:
            return
        v = self.values
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        # throttle is negated: slider up -> axes[2] = -1 -> in_thr = 2000 (climb)
        # switches: on -> axis = -1 -> rc value 2000 (see rc_joy_tx12_node)
        msg.axes = [
            v['roll'] / 100.0,
            v['pitch'] / 100.0,
            -v['throttle'] / 100.0,
            v['yaw'] / 100.0,
            -1.0 if v['switch_e'] else 0.0,
            -1.0 if v['switch_b'] else 0.0,
            -1.0 if v['switch_c'] else 0.0,
        ]
        msg.buttons = [1 if v['button_a'] else 0,
                       1 if v['button_d'] else 0]
        self.joy_publisher.publish(msg)


def build_gui(node):
    root = tk.Tk()
    root.title('Virtual Joystick (TX12) -> /joy')
    root.resizable(False, False)

    v = node.values

    # ---- top bar ----
    top = tk.Frame(root)
    top.grid(row=0, column=0, columnspan=4, pady=4)
    publish_var = tk.BooleanVar(value=True)

    def toggle_publish(_=None):
        node.publish_enabled = publish_var.get()
        status_var.set('publishing' if node.publish_enabled else 'publish paused')

    tk.Checkbutton(top, text='Publish', variable=publish_var,
                   command=toggle_publish).pack(side=tk.LEFT, padx=6)
    tk.Button(top, text='Reset (neutral)',
              command=lambda: [s.set(0) for s in sliders.values()]).pack(side=tk.LEFT, padx=6)

    # ---- sliders (vertical, up = positive) ----
    sliders = {}
    labels = {}
    for i, (name, title) in enumerate([('roll', 'Roll'),
                                       ('pitch', 'Pitch'),
                                       ('throttle', 'Throttle\nup=climb'),
                                       ('yaw', 'Yaw')]):
        frame = tk.Frame(root)
        frame.grid(row=1, column=i, padx=10, pady=4)
        tk.Label(frame, text=title, justify='center').grid(row=0, column=0)
        var = tk.DoubleVar(value=0.0)
        sliders[name] = var
        labels[name] = tk.Label(frame, text='0')
        labels[name].grid(row=2, column=0)
        tk.Scale(frame, from_=-100, to=100, orient=tk.VERTICAL, length=180,
                 resolution=1, showvalue=False, variable=var,
                 command=lambda val, n=name: set_value(n, float(val))).grid(row=1, column=0)

    def set_value(name, value):
        value = max(-100.0, min(100.0, value))
        sliders[name].set(value)
        v[name] = value
        labels[name].config(text='%+.0f' % value)

    # ---- switches (hold mode etc.) ----
    switch_row = tk.Frame(root)
    switch_row.grid(row=2, column=0, columnspan=4, pady=4)
    for i, name in enumerate(['switch_b', 'switch_c', 'switch_e']):
        var = tk.BooleanVar(value=False)
        tk.Checkbutton(switch_row, text=name.replace('switch_', 'Switch ').upper(),
                       variable=var,
                       command=lambda n=name, x=var: setattr_flag(n, x.get())
                       ).grid(row=0, column=i, padx=8)

    def setattr_flag(name, value):
        v[name] = value

    # ---- press-and-hold buttons ----
    button_row = tk.Frame(root)
    button_row.grid(row=3, column=0, columnspan=4, pady=4)
    for i, name in enumerate(['button_a', 'button_d']):
        var = tk.BooleanVar(value=False)
        btn = tk.Button(button_row, text=name.replace('button_', 'Button ').upper(),
                        width=10, relief=tk.RAISED,
                        command=lambda n=name, x=var: setattr_flag(n, x.get()))
        btn.grid(row=0, column=i, padx=8)
        btn.bind('<ButtonPress-1>', lambda e, n=name, x=var: setattr_flag(n, True))
        btn.bind('<ButtonRelease-1>', lambda e, n=name, x=var: setattr_flag(n, False))
        btn.bind('<Leave>', lambda e, n=name, x=var: setattr_flag(n, False))

    # ---- keyboard: Up/Down throttle, Left/Right yaw, W/S pitch, A/D roll ----
    keymap = {
        '<Up>': ('throttle', 5), '<Down>': ('throttle', -5),
        '<Left>': ('yaw', -5), '<Right>': ('yaw', 5),
        'w': ('pitch', 5), 's': ('pitch', -5),
        'a': ('roll', -5), 'd': ('roll', 5),
    }
    for key, (axis, step) in keymap.items():
        root.bind(key, lambda e, a=axis, s=step: set_value(a, v[a] + s))

    # ---- status bar ----
    status_var = tk.StringVar(value='publishing')
    tk.Label(root, textvariable=status_var, anchor='w',
             relief=tk.SUNKEN).grid(row=4, column=0, columnspan=4,
                                    sticky='ew', pady=(0, 4))

    def tick():
        node.publish_joy()
        root.after(PUBLISH_PERIOD_MS, tick)

    tick()
    return root


def main(args=None):
    rclpy.init(args=args)
    node = VirtualJoyNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        build_gui(node).mainloop()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
