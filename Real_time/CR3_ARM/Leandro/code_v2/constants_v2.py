# constants_v2.py
# (idêntico ao original – mantido para compatibilidade)

POINT_MEASURE = "Go to 'Measure' point (above new box)"
POINT_TAKE_BOX = "Go to 'Take Box' point (grip new box)"
POINT_ADJUST = "Go to 'Adjust' point (above slots)"
POINT_CHANGE_ABOVE = "Go to 'Change Area Above' point"
POINT_SLOT_1 = "Place in 'Slot 1'"
POINT_SLOT_2 = "Place in 'Slot 2'"
POINT_SLOT_3 = "Place in 'Slot 3'"
POINT_SLOT_4 = "Place in 'Slot 4'"
POINT_CHANGE_SLOT = "Place in 'Change Area Slot' (temporary)"

SLOT_POINTS = [POINT_SLOT_1, POINT_SLOT_2, POINT_SLOT_3, POINT_SLOT_4]

ACTION_GRIP = "!!! LIGANDO GARRA !!!"
ACTION_RELEASE = "!!! DESLIGANDO GARRA !!!"

POINT_MEASURE_CARTESIAN = [
    436.817474, -34.176186, 404.567047,
    -179.231705, -1.047668, -76.764702
]

CAMERA_ROTATION_OFFSET = 30.0

ROBOT_POINTS_DATABASE = {
    "INITIAL_POSE": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    POINT_MEASURE: [12.610082, -22.007996, -36.182922, -30.354858, 89.204308, -0.461888],
    POINT_TAKE_BOX: None,  # 🔴 IMPORTANTE: explicitamente None
    POINT_CHANGE_ABOVE: [-229.1447, -46.2188, -51.2931, 12.3037, 93.3664, -0.0255],
    POINT_CHANGE_SLOT: [-213.57, 496.95, -196.72, 176.68, 4.04, 36.07],
    POINT_ADJUST: [-110.95, -42.44, -53.42, 29.03, 93.36, -0.02],
    POINT_SLOT_1: [179.25, -531.14, -185.85, -178.76, 3.35, -148.66],
    POINT_SLOT_2: [-77.48, -555.39, -185.54, -178.73, 3.35, -175.25],
    POINT_SLOT_3: [-300.54, -473.43, -185.55, -178.73, 3.35, 160.27],
    POINT_SLOT_4: [-510.43, -232.22, -185.55, -178.73, 3.35, 127.15],
}

