from hub import port
import plotbot

plotbot.PlotBot("PlotX2", port.A, sensors=(port.D, port.F)).run()