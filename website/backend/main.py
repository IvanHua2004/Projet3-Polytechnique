from flask_cors import CORS
from flask import Flask

app = Flask(__name__)
CORS(app)


@app.route("/")
def hello_world():
    return "Hello world"


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5050)