from flask_socketio import SocketIO, emit

socketio = SocketIO(cors_allowed_origins="*", async_mode="threading")


# Frontend -> backend : relaie la commande au robot et diffuse le nouvel etat
@socketio.on("start_mission")
def handle_start_mission(data=None):
    emit("start_mission", data, broadcast=True)
    emit("State updated", {"state": "MOVING"}, broadcast=True)


# Frontend -> backend : relaie la commande au robot et diffuse le nouvel etat
@socketio.on("stop_mission")
def handle_stop_mission(data=None):
    emit("stop_mission", data, broadcast=True)
    emit("State updated", {"state": "IDLE"}, broadcast=True)


# Robot -> backend : relaie l'etat recu vers tous les clients frontend
@socketio.on("state_update")
def handle_state_update(data):
    emit("State updated", data, broadcast=True)
