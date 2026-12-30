// What the form that makes a profile and the 3D views say in the site in Spanish. `say` gives back what it is given in
// English, and what is not here. scripts/check_spanish.mjs checks that nothing is missing nor left over.

export const SPANISH = {
  // The form (profile_builder.mjs)
  "The robot": "El robot", "What carries the sensors": "Qué lleva los sensores", "A robot on wheels or legs": "Un robot con ruedas o patas",
  "A person": "Una persona", "A drone": "Un dron", "Its frame (TF)": "Su marco (TF)",
  "The place": "El lugar", "What it is like": "Cómo es", "Several floors": "Varias plantas", "One flat floor": "Una planta llana",
  "One level with slopes, or outdoors": "Un nivel con cuestas, o al aire libre",
  "Metres from one floor to the next, if you know them": "Metros de una planta a la siguiente, si los sabes",
  "Which one": "Cuál", "3D LiDAR": "LiDAR 3D", "2D laser scanner": "Láser 2D", "None": "No tiene", "Its topic": "Su topic",
  "Nearest point (m)": "Punto más cercano (m)", "Farthest point (m)": "Punto más lejano (m)",
  "More 3D LiDARs, if any: their topics, with a comma between them": "Más LiDAR 3D, si los hay: sus topics, separados por comas",
  "Traffic around it, or a group of people walking beside it (more CPU)": "Tráfico alrededor, o un grupo de gente andando a su lado (más CPU)",
  "RGB-D camera": "Cámara RGB-D", "Another RGB-D camera": "Otra cámara RGB-D",
  "Colour image": "Imagen de color", "Depth aligned to it": "Profundidad alineada con ella", "Its camera_info": "Su camera_info",
  "How many cameras": "Cuántas cámaras", "Camera": "Cámara", "colour image": "imagen de color", "depth aligned to it": "profundidad alineada con ella",
  "Other sensors": "Otros sensores", "Barometer": "Barómetro", "Wheel odometry, or another one": "Odometría de ruedas, u otra",
  "The map": "El mapa", "Finer clouds: a point every 2 cm, not every 5 (larger files)": "Nubes más finas: un punto cada 2 cm, no cada 5 (ficheros más grandes)",
  "Copy": "Copiar", "Download": "Descargar", "Copied": "Copiado", "Select the text and copy it": "Selecciona el texto y cópialo",
  "# Correct what is marked in red": "# Corrige lo marcado en rojo",
  "Not a topic's name, like /points": "No es el nombre de un topic, como /points", "Not a frame's name, like base_link": "No es el nombre de un marco, como base_link",
  "A number of metres": "Un número de metros", "A number of metres, more than the nearest": "Un número de metros, mayor que el más cercano",
  "A number of metres, or empty": "Un número de metros, o vacío",
  "Topics' names, like /rear/points, with a comma between them": "Nombres de topics, como /rear/points, separados por comas",
  "The same topic twice": "El mismo topic dos veces", "Another camera's topic": "El topic de otra cámara",
  "It needs a LiDAR or a camera": "Hace falta un LiDAR o una cámara", "A 2D laser is only for a robot on wheels": "El láser 2D es solo para un robot con ruedas",
  "A flat floor is only for a robot on wheels": "La planta llana es solo para un robot con ruedas",
  "Without an IMU or a barometer an elevator ride cannot be measured.": "Sin IMU ni barómetro no se puede medir un viaje en ascensor.",
  "To climb stairs with a LiDAR in the hand, a barometer helps.": "Para subir escaleras con un LiDAR en la mano, ayuda un barómetro.",
  "A 2D laser sees one level: only a barometer can tell it that the floor changed.": "Un láser 2D ve un solo nivel: solo un barómetro puede decirle que ha cambiado de planta.",
  "A drone without an IMU has no reliable attitude.": "Un dron sin IMU no tiene una orientación fiable.",
  "With a camera alone, the wheel odometry helps where there is little to see.": "Con solo una cámara, la odometría de ruedas ayuda donde hay poco que ver.",
  "Each camera and each LiDAR needs its place on the robot in TF, well calibrated, and all of them the same clock.":
    "Cada cámara y cada LiDAR necesita su posición en el robot en TF, bien calibrada, y todos el mismo reloj.",
  "The GPS places the map on the Earth and corrects its drift outdoors. If the receiver publishes its covariance, that is how much each fix counts.":
    "El GPS sitúa el mapa en la Tierra y corrige su deriva al aire libre. Si el receptor publica su covarianza, eso es lo que cuenta cada posición.",
  // The comments of the profile that it writes
  "# m: far enough to leave the robot's body out": "# m: lo bastante lejos para dejar fuera el cuerpo del robot",
  "# more LiDARs, joined to the first": "# más LiDAR, unidos al primero",
  "# what goes along with the robot does not hold its odometry back; more CPU": "# lo que se mueve con el robot no frena su odometría; más CPU",
  "# aligned to the colour image": "# alineada con la imagen de color", "# m: where the camera is accurate": "# m: donde la cámara es precisa",
  "# they work with the first one": "# trabajan con la primera", "# from its datasheet": "# de su hoja de datos", "# the LiDAR uses it too": "# el LiDAR también la usa",
  "# without it the camera does not recognise places": "# sin él la cámara no reconoce los sitios",
  "# m between floors; null: not known": "# m entre plantas; null: no se sabe",
  "# m between the points of the saved clouds": "# m entre los puntos de las nubes guardadas",
  "# puts the floors together at the end": "# une las plantas al final",
  // The 3D views (media/*_3d)
  "This browser cannot show the 3D view (it needs WebGL 2).": "Este navegador no puede mostrar la vista en 3D (necesita WebGL 2).",
  "A building mapped by StrataSLAM": "Un edificio mapeado con StrataSLAM", "Loading the building…": "Cargando el edificio…",
  "A map made by StrataSLAM": "Un mapa hecho con StrataSLAM", "Loading the map…": "Cargando el mapa…", "What is shown": "Qué se muestra",
  "The scenarios StrataSLAM is tested in": "Los escenarios con los que se prueba StrataSLAM", "Loading the scenarios…": "Cargando los escenarios…",
  "floor 0": "planta 0", "floor 1": "planta 1", "floor 2": "planta 2", "robot's path": "camino del robot", "roof": "tejado", "floors apart": "separar plantas",
  "Aerial photo: PNOA, CC BY 4.0 scne.es · Building outlines: Dirección General del Catastro": "Foto aérea: PNOA, CC BY 4.0 scne.es · Contornos de los edificios: Dirección General del Catastro",
  "Three floors and an elevator": "Tres plantas y un ascensor", "as the odometry left them": "como las dejó la odometría", "after strataslam fuse": "después de strataslam fuse",
  "A map made in two recordings": "Un mapa hecho con dos grabaciones", "first recording": "primera grabación", "added by the second": "añadido por la segunda",
  "The building as a NavMap": "El edificio como NavMap", "elevator": "ascensor", "floors": "plantas", "cost": "coste", "clearance": "altura libre",
  "distance to the route": "distancia al recorrido", "free": "libre", "lethal": "infranqueable", "unknown": "desconocido",
  "4 m or more": "4 m o más", "8 m or more": "8 m o más", "not measured": "sin medir",
  "An office, mapped by a Tiago robot": "Una oficina, mapeada por un robot Tiago", "2D laser alone": "Solo láser 2D", "2D laser and camera": "Láser 2D y cámara",
  "Camera alone": "Solo cámara", "2D map: occupied": "Mapa 2D: ocupado", "2D map: free": "Mapa 2D: libre",
  "A simulated two-storey building": "Un edificio simulado de dos plantas", "fused": "unidas",
  "Previous scenario": "Escenario anterior", "Scenario": "Escenario", "Next scenario": "Escenario siguiente", "Walk it": "Recorrerlo", "Stop": "Parar",
  "where the robot went": "por dónde fue el robot", "where StrataSLAM says": "por dónde dice StrataSLAM", "all its figures": "todas sus cifras",
  "1 floor": "1 planta", " visited, as many found; path off by ": " visitadas, las mismas encontradas; error del camino: ", " cm (RMS, floor by floor) · ": " cm (RMS, planta a planta) · ",
  "One floor with a camera": "Una planta con una cámara", "One floor with a LiDAR": "Una planta con un LiDAR",
  "Two identical floors, by the stairs": "Dos plantas idénticas, por las escaleras",
  "Two identical floors, by elevator, with a barometer": "Dos plantas idénticas, en ascensor, con barómetro",
  "Two identical floors, by elevator, with an IMU": "Dos plantas idénticas, en ascensor, con IMU",
  "An elevator that no sensor feels": "Un ascensor que ningún sensor nota", "Two floors, by a ramp": "Dos plantas, por una rampa",
  "A drone up through the atrium": "Un dron que sube por el atrio", "One floor with camera and LiDAR": "Una planta con cámara y LiDAR",
  "Three identical floors, by stairs and elevator": "Tres plantas idénticas, por escaleras y ascensor", "One second in the dark": "Un segundo a oscuras",
  "Two floors, by a very gentle ramp": "Dos plantas, por una rampa muy suave", "One second in the dark, with wheels": "Un segundo a oscuras, con ruedas",
  "Four identical floors, up by elevator and down the stairs": "Cuatro plantas idénticas, subiendo en ascensor y bajando por las escaleras",
  "Two identical floors, by a ramp": "Dos plantas idénticas, por una rampa", "Two identical floors, by a very gentle ramp": "Dos plantas idénticas, por una rampa muy suave",
  "A lap of a single floor that ends where it began. The loop has to close, and no second floor may appear.":
    "Una vuelta a una sola planta que acaba donde empezó. El bucle tiene que cerrarse, y no puede aparecer una segunda planta.",
  "The same lap of a single floor, with a LiDAR in place of the camera.": "La misma vuelta a una sola planta, con un LiDAR en lugar de la cámara.",
  "Both floors look exactly the same to the camera. The usual mistake is to take the second for the first and draw one on top of the other.":
    "Las dos plantas son exactamente iguales para la cámara. El error habitual es tomar la segunda por la primera y dibujar una encima de la otra.",
  "Inside the cabin the camera sees nothing move. Only the air pressure says that the robot went up.":
    "Dentro de la cabina la cámara no ve moverse nada. Solo la presión del aire dice que el robot ha subido.",
  "The same ride without a barometer: the cabin's push and brake, felt by the IMU, give the height.":
    "El mismo viaje sin barómetro: el arranque y la frenada de la cabina, que nota la IMU, dan la altura.",
  "Neither IMU nor barometer: the floor reached can only be recognised as new because it looks different. Its height comes from the storey height given, and its place from the corners of the shaft, marked on both floors.":
    "Sin IMU ni barómetro: la planta a la que llega solo se reconoce como nueva porque se ve distinta. Su altura sale de la altura entre plantas indicada, y su posición, de las esquinas del hueco, marcadas en las dos plantas.",
  "The height changes little by little, with no steps to tell one floor from the next.": "La altura cambia poco a poco, sin peldaños que separen una planta de la siguiente.",
  "A straight vertical flight from the ground floor to the top one, past the one between: no stairs, no ramp, no elevator.":
    "Un vuelo vertical de la planta baja a la última, pasando por la de en medio: sin escaleras, rampa ni ascensor.",
  "Both sensors at once: the map has to be as good as with the better of the two.": "Los dos sensores a la vez: el mapa tiene que ser tan bueno como con el mejor de los dos.",
  "The whole system together: camera, LiDAR and IMU, two ways of changing floor, and the final fusion.":
    "Todo el sistema junto: cámara, LiDAR e IMU, dos formas de cambiar de planta y la fusión final.",
  "The camera goes black in the middle of a floor. The robot is lost for a moment and must find itself on the same floor, not on a new one.":
    "La cámara se queda a oscuras en mitad de una planta. El robot se pierde un momento y tiene que encontrarse en la misma planta, no en una nueva.",
  "2.9 degrees over flights of 30 m: so gentle that it is easily taken for level ground.": "2.9 grados en tramos de 30 m: tan suave que es fácil tomarla por suelo llano.",
  "The same blackout as S12, but the wheels carry the robot through it.": "El mismo apagón que en el S12, pero las ruedas guían al robot mientras dura.",
  "Three rides up and all the stairs down, to end where it started: any error in a height shows at the end.":
    "Tres viajes hacia arriba y todas las escaleras hacia abajo, para acabar donde empezó: cualquier error de altura se ve al final.",
  "S03 with a ramp in place of the stairs: the same lap on two floors that look alike.": "El S03 con una rampa en lugar de las escaleras: la misma vuelta en dos plantas que se ven iguales.",
  "The two difficulties at once: floors that look alike, and a slope that is hard to notice.": "Las dos dificultades a la vez: plantas que se ven iguales y una cuesta difícil de notar.",
};

export const spanish = () => typeof document !== "undefined" && document.documentElement.lang === "es";
export const say = (text) => (spanish() && Object.hasOwn(SPANISH, text) ? SPANISH[text] : text);

// A page of its own (the 3D views), in the language of the page that opens it: index.html?lang=es.
export function sayPage() {
  if (new URLSearchParams(location.search).get("lang") !== "es") return;
  document.documentElement.lang = "es";
  document.title = say(document.title);
  for (const e of document.querySelectorAll("[aria-label]")) e.setAttribute("aria-label", say(e.getAttribute("aria-label")));
  const texts = document.createTreeWalker(document.body, NodeFilter.SHOW_TEXT, (n) => (n.parentElement.closest("script") ? NodeFilter.FILTER_REJECT : NodeFilter.FILTER_ACCEPT));
  while (texts.nextNode()) {
    const text = texts.currentNode.data.trim();
    if (text) texts.currentNode.data = texts.currentNode.data.replace(text, () => say(text));
  }
}
