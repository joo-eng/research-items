from hub import port
import plotbot

plotbot.PlotBot("PlotY", port.A, pen_port=port.B, sensors=(port.C, port.E), sensor_stops_me=True).run()