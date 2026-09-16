from flask_socketio import SocketIO, emit

socketio = SocketIO(cors_allowed_origins="*", async_mode="threading")


# Frontend -> backend : relaie la commande au robot et diffuse le nouvel etat
@socketio.on("start_mission")
def handle_start_mission(data=None):
    robot_id = (data or {}).get("id")
    emit("start_mission", {"id": robot_id}, broadcast=True, include_self=False)


# Frontend -> backend : relaie la commande au robot et diffuse le nouvel etat
@socketio.on("stop_mission")
def handle_stop_mission(data=None):
    robot_id = (data or {}).get("id")
    emit("stop_mission", {"id": robot_id}, broadcast=True, include_self=False)


# Robot -> backend : relaie l'etat recu vers tous les clients frontend
@socketio.on("state_update")
def handle_state_update(data):
    emit("State updated", data, broadcast=True, include_self=False)
