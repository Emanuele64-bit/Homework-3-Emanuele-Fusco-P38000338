# #!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("../../plot/data.csv")  # cambia nome se diverso

# plt.plot(df["/fmu/out/vehicle_local_position/x"], df["/fmu/out/vehicle_local_position/y"])  # nomi colonne come nel CSV
# plt.xlabel("x_global [m]")
# plt.ylabel("y_global [m]")
# plt.axis("equal")
# plt.grid(True)
# plt.title("Traiettoria nel piano XY")
# plt.show()


# Secondo script Chatgpt
# Mostra i nomi delle colonne per verificare
print("Colonne disponibili:", df.columns)

# Scegli le colonne corrette per x e y
x_col = "/fmu/out/vehicle_local_position/x"  # modifica se nel tuo CSV si chiama diversamente
y_col = "/fmu/out/vehicle_local_position/y"  # modifica se nel tuo CSV si chiama diversamente

# Converti in numerico (trasforma valori non validi in NaN)
df[x_col] = pd.to_numeric(df[x_col], errors='coerce')
df[y_col] = pd.to_numeric(df[y_col], errors='coerce')

# Rimuovi righe con valori NaN
df = df.dropna(subset=[x_col, y_col])

# Controlla quante righe valide ci sono
print("Numero di punti validi:", len(df))

# Crea il grafico
plt.figure(figsize=(8,6))
plt.plot(df[x_col], df[y_col], marker='o', linestyle='-')  # marker per vedere tutti i punti
plt.xlabel(f"{x_col} [unità]")
plt.ylabel(f"{y_col} [unità]")
plt.axis("equal")  # mantiene proporzioni corrette
plt.grid(True)
plt.title("Traiettoria nel piano XY")
plt.show()




# import rclpy
# from rclpy.node import Node

# # <<< CAMBIA QUI IL TIPO MESSAGGIO SE SERVE >>>
# from px4_msgs.msg import VehicleLocalPosition

# import matplotlib.pyplot as plt
# from matplotlib.animation import FuncAnimation
# from collections import deque


# class XYPlotNode(Node):
#     def __init__(self):
#         super().__init__('xy_plot_node')

#         # Parametri
#         self.declare_parameter('topic', '/fmu/out/vehicle_local_position')
#         self.declare_parameter('buffer_size', 2000)

#         topic = self.get_parameter('topic').get_parameter_value().string_value
#         buffer_size = self.get_parameter('buffer_size').get_parameter_value().integer_value

#         self.get_logger().info(f'Subscribing to topic: {topic}')
#         self.get_logger().info(f'Buffer size: {buffer_size} samples')

#         # Code di punti (limitate per non esplodere in memoria)
#         self.x_data = deque(maxlen=buffer_size)
#         self.y_data = deque(maxlen=buffer_size)

#         # Subscriber
#         self.subscription = self.create_subscription(
#             VehicleLocalPosition,   # <<< CAMBIA TIPO MESSAGGIO QUI SE SERVE
#             topic,
#             self.callback,
#             10
#         )

#         # Setup matplotlib
#         plt.ion()
#         self.fig, self.ax = plt.subplots()
#         self.line, = self.ax.plot([], [], marker='.', linestyle='-')
#         self.ax.set_xlabel('X [m]')
#         self.ax.set_ylabel('Y [m]')
#         self.ax.set_title('Traiettoria XY')
#         self.ax.grid(True)
#         self.ax.axis('equal')  # scala uguale su X e Y

#         # Timer per aggiornare il plot ogni 100 ms
#         self.timer = self.create_timer(0.1, self.update_plot)

#     def callback(self, msg: VehicleLocalPosition):
#         # Per VehicleLocalPosition i campi si chiamano x, y
#         x = msg.x
#         y = msg.y

#         # Filtra NaN / valori non validi
#         if x != x or y != y:  # controllo NaN
#             return

#         self.x_data.append(x)
#         self.y_data.append(y)

#     def update_plot(self):
#         if len(self.x_data) == 0:
#             return

#         self.line.set_data(self.x_data, self.y_data)

#         # Adatta i limiti dell'asse
#         self.ax.relim()
#         self.ax.autoscale_view()

#         self.ax.figure.canvas.draw()
#         self.ax.figure.canvas.flush_events()


# def main(args=None):
#     rclpy.init(args=args)
#     node = XYPlotNode()

#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()
#         rclpy.shutdown()
#         plt.ioff()
#         plt.show()


# if __name__ == '__main__':
#     main()