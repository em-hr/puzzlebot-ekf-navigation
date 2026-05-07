PAQUETE PARA NAVEGACIÓN REACTIVA Y PICK AND PLACE DE UN PUZZLEBOT 

TEC DE MONTERREY CAMPUS ESTADO DE MÉXICO

AUTORES: JULIÁN CAMARGO PATIÑO | EMILIO HERNÁNDEZ RODRÍGUEZ

NODOS:

ekf_pasos.py: Nodo de un filtro extendido de Kalman, ajustado para el puzzlebot13 (IMPORTANTE CAMBIAR EL DICCIONARIO DE ARUCOS SI CAMBIA LA PISTA)

pick_place3.py: Nodo con la maquina de estados que controla tanto la navegación reactiva como la lógica para tomar un objeto y dejarlo (IMPORTANTE EL ARUCO DEL OBJETO ES EL 0)

camera_check.py: Nodo para obtener las varianzas del error de la camara, hecho para ajustar la matriz de observación del ekf

motor_analysis: Nodo para obtener las varianzas del error en los motores del puzzlebot, se deben de ver los valores en excel pero sirven para obtener los valores de propagación de la elipse del ekf
