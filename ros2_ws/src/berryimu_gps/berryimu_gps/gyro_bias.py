"""Seguimiento del bias del giroscopio con el robot quieto (ZUPT).

El bias se mide al arrancar, pero se corre con la temperatura: en la prueba
en pasto, 30 min despues del arranque quedaba un residuo de 0,4-0,6 deg/s
en z, y el EKF creia que el robot giraba 8-12 deg en cada recta de 5 m que
en realidad salio derecha. Mientras la odometria de ruedas dice que el
robot esta quieto, el giro medido es todo bias: se lo sigue con un filtro
pasa bajos lento.
"""


class StillBiasTracker:
    def __init__(self, tau_s=5.0, still_time_s=1.0, lin_eps=0.005, ang_eps=0.01,
                 max_rate_lsb=230.0, odom_timeout_s=0.5):
        self.tau = tau_s                  # constante de tiempo del filtro [s]
        self.still_time = still_time_s    # quieto al menos este tiempo antes de corregir [s]
        self.lin_eps = lin_eps            # |vx| de odometria por debajo = quieto [m/s]
        self.ang_eps = ang_eps            # |wz| de odometria por debajo = quieto [rad/s]
        self.max_rate = max_rate_lsb      # giro residual maximo aceptado [LSB] (230 = 2 deg/s)
        self.odom_timeout = odom_timeout_s
        self.still_since = None
        self.last_odom = None

    def odom(self, t, vx, wz):
        self.last_odom = t
        if abs(vx) < self.lin_eps and abs(wz) < self.ang_eps:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None

    def is_still(self, t):
        return (self.still_since is not None and self.last_odom is not None
                and t - self.last_odom <= self.odom_timeout
                and t - self.still_since >= self.still_time)

    def update(self, t, dt, raw, bias):
        """raw y bias: (x, y, z) en LSB. Devuelve el bias nuevo (o el mismo)."""
        if dt <= 0.0 or not self.is_still(t):
            return list(bias)
        resid = [r - b for r, b in zip(raw, bias)]
        if any(abs(e) > self.max_rate for e in resid):   # se esta moviendo (o lo levantaron)
            return list(bias)
        a = min(1.0, dt / self.tau)
        return [b + a * e for b, e in zip(bias, resid)]
