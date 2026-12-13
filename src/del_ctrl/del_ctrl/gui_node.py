import threading
import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from del_inter.srv import GoTo
from del_inter.action import CargoTransfer


class BotGuiNode(Node):
    def __init__(self):
        super().__init__('bot_gui_node')
        self.go_to_cli = self.create_client(GoTo, '/go_to')
        self.cargo_cli = ActionClient(self, CargoTransfer, '/cargo_transfer')
        self.current_zone = 'L'
        self.create_subscription(String, '/current_zone', self.zone_cb, 10)

    def zone_cb(self, msg):
        self.current_zone = msg.data


def main():
    rclpy.init()
    ros_node = BotGuiNode()

    # Spin ROS 2 in a background thread so the GUI stays responsive
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    root.title('del_bot Control Panel')
    root.geometry('420x360')
    root.configure(padx=16, pady=16)

    zone_var = tk.StringVar(value='Current Zone: L')
    status_var = tk.StringVar(value='Status: Ready')
    weight_var = tk.StringVar(value='0.0')

    tk.Label(root, textvariable=zone_var, font=('Arial', 14, 'bold'), fg='#1a5fb4').pack(pady=(0, 10))

    # --- Navigation Buttons ---
    nav_frame = tk.LabelFrame(root, text='Navigation (/go_to)', padx=10, pady=10)
    nav_frame.pack(fill='x', pady=6)

    def call_go_to(target_zone):
        def task():
            status_var.set(f'Status: Driving to Zone {target_zone}...')
            if not ros_node.go_to_cli.wait_for_service(timeout_sec=2.0):
                status_var.set('Error: /go_to service unavailable')
                return
            req = GoTo.Request()
            req.target = target_zone
            future = ros_node.go_to_cli.call_async(req)
            while not future.done():
                threading.Event().wait(0.05)
            res = future.result()
            status_var.set(f'Status: {res.message}')
        threading.Thread(target=task, daemon=True).start()

    for z in ['L', 'A', 'B', 'C', 'D']:
        tk.Button(nav_frame, text=f'Zone {z}', width=6, height=2,
                  command=lambda zone=z: call_go_to(zone)).pack(side='left', padx=4)

    # --- Cargo Transfer Controls ---
    cargo_frame = tk.LabelFrame(root, text='Cargo Transfer (/cargo_transfer)', padx=10, pady=10)
    cargo_frame.pack(fill='x', pady=10)

    top_row = tk.Frame(cargo_frame)
    top_row.pack(fill='x', pady=(0, 8))
    tk.Label(top_row, text='Weight (kg, 0 = random):').pack(side='left')
    tk.Entry(top_row, textvariable=weight_var, width=8).pack(side='left', padx=6)

    progress = ttk.Progressbar(cargo_frame, orient='horizontal', length=340, mode='determinate')
    progress.pack(pady=6)

    def send_cargo(op):
        def task():
            try:
                w = float(weight_var.get()) if op == 'LOAD' else 0.0
            except ValueError:
                status_var.set('Error: Enter a valid number for weight')
                return

            progress['value'] = 0
            status_var.set(f'Status: Sending {op} goal...')
            if not ros_node.cargo_cli.wait_for_server(timeout_sec=2.0):
                status_var.set('Error: /cargo_transfer action unavailable')
                return

            goal = CargoTransfer.Goal()
            goal.operation = op
            goal.weight = w

            def feedback_cb(fb_msg):
                progress['value'] = fb_msg.feedback.progress_percentage
                status_var.set(f'Status: {op} {fb_msg.feedback.progress_percentage:.0f}% ({fb_msg.feedback.current_weight:.1f} kg)')

            send_future = ros_node.cargo_cli.send_goal_async(goal, feedback_callback=feedback_cb)
            while not send_future.done():
                threading.Event().wait(0.05)
            goal_handle = send_future.result()
            if not goal_handle.accepted:
                status_var.set('Status: Goal rejected by server')
                return

            res_future = goal_handle.get_result_async()
            while not res_future.done():
                threading.Event().wait(0.05)
            res = res_future.result().result
            status_var.set(f'Status: {res.status_message}')
        threading.Thread(target=task, daemon=True).start()

    btn_row = tk.Frame(cargo_frame)
    btn_row.pack()
    tk.Button(btn_row, text='LOAD (Zone L only)', bg='#2ec27e', fg='white', width=18,
              command=lambda: send_cargo('LOAD')).pack(side='left', padx=6)
    tk.Button(btn_row, text='UNLOAD (Zones A-D)', bg='#e66100', fg='white', width=18,
              command=lambda: send_cargo('UNLOAD')).pack(side='left', padx=6)

    tk.Label(root, textvariable=status_var, wraplength=380, justify='left', fg='#333333').pack(pady=(8, 0))

    # Periodic UI refresh for current zone label
    def refresh_ui():
        zone_var.set(f'Current Zone: {ros_node.current_zone}')
        root.after(250, refresh_ui)

    refresh_ui()
    root.mainloop()
    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
