import pandas as pd
import numpy as np
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
import folium
import gpxpy
import gpxpy.gpx
from datetime import datetime
import requests
import polyline
import time
from geopy.distance import geodesic
import warnings
warnings.filterwarnings('ignore')


def type_translate(type='distance'):
    return "menor distância" if type == 'distance' else "menor tempo"

class EfficientTravelingSalesmanOSM:
    def __init__(self, use_online_api=True):
        """
        Inicializa o resolvedor de TSP com opções de roteamento
        
        Args:
            use_online_api: Usa API OSRM online (True) ou cálculo geodésico (False)
        """
        self.use_online_api = use_online_api
        self.points_df = None
        self.distance_matrix = None
        self.time_matrix = None
        self.routes_cache = {}
        
        # Configuração da API OSRM
        self.osrm_base_url = "http://router.project-osrm.org/route/v1/driving/"
    
    def read_points_csv(self, csv_path):
        """Lê os pontos a serem visitados de um arquivo CSV"""
        print(f"📋 Lendo pontos do arquivo: {csv_path}")
        
        self.points_df = pd.read_csv(csv_path)
        
        # Valida as colunas necessárias
        required_cols = ['latitude', 'longitude', 'descricao']
        for col in required_cols:
            if col not in self.points_df.columns:
                raise ValueError(f"Coluna '{col}' não encontrada no CSV")
        
        print(f"✅ Pontos carregados: {len(self.points_df)}")
        return self.points_df
    
    def get_route_between_points(self, point1, point2):
        """
        Obtém rota entre dois pontos usando API OSRM ou cálculo geodésico
        """
        lat1, lon1 = point1
        lat2, lon2 = point2
        
        # Chave única para cache
        cache_key = f"{lat1},{lon1}_{lat2},{lon2}"
        
        if cache_key in self.routes_cache:
            return self.routes_cache[cache_key]
        
        if self.use_online_api:
            # Usa API OSRM online
            url = f"{self.osrm_base_url}{lon1},{lat1};{lon2},{lat2}"
            params = {
                'overview': 'full',
                'geometries': 'polyline',
                'steps': 'false'
            }
            
            try:
                response = requests.get(url, params=params, timeout=30)
                response.raise_for_status()
                data = response.json()
                
                if data['code'] == 'Ok' and len(data['routes']) > 0:
                    route_data = {
                        'distance': data['routes'][0]['distance'],
                        'duration': data['routes'][0]['duration'],
                        'geometry': data['routes'][0]['geometry']
                    }
                    
                    self.routes_cache[cache_key] = route_data
                    return route_data
                    
            except requests.exceptions.RequestException as e:
                print(f"⚠️  Erro na API OSRM: {e}")
        
        # Fallback: distância geodésica
        direct_distance = geodesic(point1, point2).meters
        route_data = {
            'distance': direct_distance,
            'duration': direct_distance / 13.8889,  # Assume 50 km/h
            'geometry': None
        }
        
        self.routes_cache[cache_key] = route_data
        return route_data
    
    def build_distance_matrices(self):
        """Constrói matrizes de distância e tempo"""
        print("🧮 Construindo matrizes de distância e tempo...")
        
        n = len(self.points_df)
        distance_matrix = np.zeros((n, n))
        time_matrix = np.zeros((n, n))
        
        total_pairs = (n * (n - 1)) // 2
        current_pair = 0
        inicio = time.time()

        for i in range(n):
            for j in range(i + 1, n):
                current_pair += 1
                
                if current_pair % 10 == 0 or current_pair == total_pairs:
                    decorrido = time.time() - inicio
                    tempo_por_iteracao = decorrido / current_pair
                    iteracoes_restantes = total_pairs - current_pair
                    tempo_restante = tempo_por_iteracao * iteracoes_restantes

                    # Formatação em HH:MM:SS
                    horas = int(tempo_restante // 3600)
                    minutos = int((tempo_restante % 3600) // 60)
                    segundos = int(tempo_restante % 60)

                    percentual = (current_pair / total_pairs) * 100
                    print(f"  🔄 Consultando rota {current_pair} de {total_pairs} ({percentual:.1f}%). "
                          f"Tempo restante: {horas:02d}:{minutos:02d}:{segundos:02d}\r", end='')
                
                # Obtém coordenadas
                coord_i = (self.points_df.iloc[i]['latitude'], 
                          self.points_df.iloc[i]['longitude'])
                coord_j = (self.points_df.iloc[j]['latitude'], 
                          self.points_df.iloc[j]['longitude'])
                
                # Consulta rota
                route_info = self.get_route_between_points(coord_i, coord_j)
                
                # Preenche matrizes
                distance_matrix[i][j] = route_info['distance']
                distance_matrix[j][i] = route_info['distance']
                
                time_matrix[i][j] = route_info['duration']
                time_matrix[j][i] = route_info['duration']
                
                if self.use_online_api and current_pair % 10 == 0:
                    time.sleep(0.1)
        
        self.distance_matrix = distance_matrix.astype(int)
        self.time_matrix = time_matrix.astype(int)
        
        print("✅ Matrizes construídas com sucesso!")
        return self.distance_matrix, self.time_matrix

    def solve_tsp(self, matrix, matrix_type='distance', time_limit_seconds=30):
        """Resolve o TSP usando Google OR-Tools"""
        print(f"🧠 Resolvendo TSP para {type_translate(matrix_type)}...")
        
        n = len(matrix)
        
        manager = pywrapcp.RoutingIndexManager(n, 1, 0)
        routing = pywrapcp.RoutingModel(manager)
        
        def distance_callback(from_index, to_index):
            from_node = manager.IndexToNode(from_index)
            to_node = manager.IndexToNode(to_index)
            return int(matrix[from_node][to_node])
        
        transit_callback_index = routing.RegisterTransitCallback(distance_callback)
        routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
        
        search_parameters = pywrapcp.DefaultRoutingSearchParameters()
        search_parameters.first_solution_strategy = (
            routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        )
        search_parameters.local_search_metaheuristic = (
            routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
        )
        search_parameters.time_limit.FromSeconds(time_limit_seconds)
        
        solution = routing.SolveWithParameters(search_parameters)
        
        if solution:
            print("✅ Solução encontrada!")
            
            index = routing.Start(0)
            route = []
            total_cost = 0
            
            while not routing.IsEnd(index):
                node_index = manager.IndexToNode(index)
                route.append(node_index)
                previous_index = index
                index = solution.Value(routing.NextVar(index))
                total_cost += routing.GetArcCostForVehicle(previous_index, index, 0)
            
            route.append(manager.IndexToNode(index))
            
            unit = "metros" if matrix_type == 'distance' else "segundos"
            print(f"   Custo total: {total_cost:,} {unit}")
            
            return route, total_cost
        else:
            print("❌ Não foi possível encontrar uma solução")
            return None, None
    
    def get_detailed_route(self, optimized_route, matrix_type='distance'):
        """Obtém a geometria detalhada da rota otimizada"""
        print(f"🗺️  Obtendo rota detalhada ({type_translate(matrix_type)})...")
        
        full_coordinates = []
        waypoints_info = []
        
        for i in range(len(optimized_route) - 1):
            start_idx = optimized_route[i]
            end_idx = optimized_route[i + 1]
            
            coord_start = (self.points_df.iloc[start_idx]['latitude'],
                          self.points_df.iloc[start_idx]['longitude'])
            coord_end = (self.points_df.iloc[end_idx]['latitude'],
                        self.points_df.iloc[end_idx]['longitude'])
            
            route_info = self.get_route_between_points(coord_start, coord_end)
            
            if route_info.get('geometry'):
                try:
                    segment_coords = polyline.decode(route_info['geometry'])
                    for lat, lon in segment_coords:
                        full_coordinates.append({
                            'latitude': lat,
                            'longitude': lon
                        })
                except:
                    full_coordinates.append({
                        'latitude': coord_start[0],
                        'longitude': coord_start[1]
                    })
                    full_coordinates.append({
                        'latitude': coord_end[0],
                        'longitude': coord_end[1]
                    })
            else:
                full_coordinates.append({
                    'latitude': coord_start[0],
                    'longitude': coord_start[1]
                })
                full_coordinates.append({
                    'latitude': coord_end[0],
                    'longitude': coord_end[1]
                })
            
            point_info = self.points_df.iloc[start_idx]
            waypoints_info.append({
                'order': i + 1,
                'latitude': point_info['latitude'],
                'longitude': point_info['longitude'],
                'description': point_info['descricao'],
                'original_index': start_idx
            })
        
        last_idx = optimized_route[-1]
        last_point = self.points_df.iloc[last_idx]
        waypoints_info.append({
            'order': len(optimized_route),
            'latitude': last_point['latitude'],
            'longitude': last_point['longitude'],
            'description': last_point['descricao'],
            'original_index': last_idx
        })
        
        print(f"   Rota detalhada com {len(full_coordinates)} pontos")
        return full_coordinates, waypoints_info
    
    def visualize_route(self, route_coords, waypoints, title="Rota Otimizada"):
        """Visualiza a rota em um mapa interativo"""
        print("🎨 Gerando visualização do mapa...")
        
        if not route_coords:
            print("⚠️  Nenhuma coordenada para visualizar")
            return None, None
        
        center_lat = np.mean([c['latitude'] for c in route_coords])
        center_lon = np.mean([c['longitude'] for c in route_coords])
        
        m = folium.Map(
            location=[center_lat, center_lon],
            zoom_start=13,
            tiles='OpenStreetMap'
        )
        
        route_locations = [(c['latitude'], c['longitude']) for c in route_coords]
        folium.PolyLine(
            route_locations,
            color='blue',
            weight=4,
            opacity=0.8,
            popup=title
        ).add_to(m)
        
        for i, point in enumerate(waypoints):
            if i == 0:
                icon_color = 'green'
            elif i == len(waypoints) - 1:
                icon_color = 'red'
            else:
                icon_color = 'orange'
            
            folium.Marker(
                location=[point['latitude'], point['longitude']],
                popup=f"<b>{point['order']}. {point['description']}</b>",
                icon=folium.Icon(color=icon_color, icon='info-sign')
            ).add_to(m)
        
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        map_file = f"rota_{title.lower().replace(' ', '_')}_{timestamp}.html"
        m.save(map_file)
        
        print(f"✅ Mapa salvo como: {map_file}")
        return m, map_file
    
    def save_gpx(self, route_coords, waypoints, filename="rota_otimizada.gpx"):
        """Salva a rota em formato GPX"""
        print(f"💾 Salvando rota no arquivo GPX: {filename}")
        
        gpx = gpxpy.gpx.GPX()
        gpx_route = gpxpy.gpx.GPXRoute()
        gpx_route.name = "Rota Otimizada - Caixeiro Viajante"
        gpx.routes.append(gpx_route)
        
        for coord in route_coords:
            point = gpxpy.gpx.GPXRoutePoint(
                latitude=coord['latitude'],
                longitude=coord['longitude']
            )
            gpx_route.points.append(point)
        
        for point in waypoints:
            waypoint = gpxpy.gpx.GPXWaypoint(
                latitude=point['latitude'],
                longitude=point['longitude'],
                name=f"{point['order']}. {point['description']}"
            )
            gpx.waypoints.append(waypoint)
        
        with open(filename, 'w', encoding='utf-8') as f:
            f.write(gpx.to_xml())
        
        print(f"✅ Arquivo GPX salvo: {filename}")
        return filename
    
    def run_optimization(self, csv_path, output_prefix="viagem"):
        """Executa todo o pipeline de otimização"""
        print("=" * 70)
        print("🚀 INICIANDO OTIMIZAÇÃO EFICIENTE")
        print("=" * 70)
        
        results = {}
        
        try:
            self.read_points_csv(csv_path)
            dist_matrix, time_matrix = self.build_distance_matrices()
            
            # Rota mais curta
            print("\n📍 CALCULANDO ROTA MAIS CURTA")
            route_dist, total_dist = self.solve_tsp(dist_matrix, 'distance')
            
            if route_dist:
                route_coords_dist, waypoints_dist = self.get_detailed_route(route_dist, 'distance')
                map_dist, map_file_dist = self.visualize_route(
                    route_coords_dist, waypoints_dist,
                    "Rota Mais Curta"
                )
                gpx_file_dist = self.save_gpx(
                    route_coords_dist, waypoints_dist,
                    f"{output_prefix}_menor_distancia.gpx"
                )
                
                results['shortest_route'] = {
                    'route': route_dist,
                    'total_distance': total_dist,
                    'map_file': map_file_dist,
                    'gpx_file': gpx_file_dist
                }
            
            # Rota mais rápida
            print("\n⏱️  CALCULANDO ROTA MAIS RÁPIDA")
            route_time, total_time = self.solve_tsp(time_matrix, 'time')
            
            if route_time:
                route_coords_time, waypoints_time = self.get_detailed_route(route_time, 'time')
                map_time, map_file_time = self.visualize_route(
                    route_coords_time, waypoints_time,
                    "Rota Mais Rápida"
                )
                gpx_file_time = self.save_gpx(
                    route_coords_time, waypoints_time,
                    f"{output_prefix}_menor_tempo.gpx"
                )
                
                results['fastest_route'] = {
                    'route': route_time,
                    'total_time': total_time,
                    'map_file': map_file_time,
                    'gpx_file': gpx_file_time
                }
            
            # Relatório
            print("\n📊 RELATÓRIO FINAL")
            if 'shortest_route' in results:
                info = results['shortest_route']
                print(f"\n📍 ROTA MAIS CURTA:")
                print(f"   • Distância: {info['total_distance']:,} m")
                print(f"   • GPX: {info['gpx_file']}")
            
            if 'fastest_route' in results:
                info = results['fastest_route']
                print(f"\n⏱️  ROTA MAIS RÁPIDA:")
                print(f"   • Tempo: {info['total_time']/60:.1f} min")
                print(f"   • GPX: {info['gpx_file']}")
            
            print(f"\n💾 Rotas em cache: {len(self.routes_cache)}")
            
        except Exception as e:
            print(f"\n❌ ERRO: {str(e)}")
            import traceback
            traceback.print_exc()
        
        print("\n✅ PROCESSAMENTO CONCLUÍDO")
        return results

def main():
    """Função principal"""
    CSV_FILE = input("Caminho do arquivo CSV com pontos: ").strip()
    OUTPUT_PREFIX = input("Prefixo para arquivos de saída [viagem]: ").strip()
    
    print("🔧 Solver Eficiente - Caixeiro Viajante")
    
    # Usar API online ou cálculo geodésico?
    use_online = input("Usar API online do OSRM? (s/n): ").strip().lower() == 's'
    
    # Criar e executar solver
    solver = EfficientTravelingSalesmanOSM(use_online_api=use_online)
    results = solver.run_optimization(CSV_FILE, OUTPUT_PREFIX)
    
    print("\n📝 Dica: Para maior precisão, execute um servidor OSRM local")
    print("   docker run -t -i -p 5000:5000 osrm/osrm-backend osrm-routed mapa.osrm")

if __name__ == "__main__":
    main()