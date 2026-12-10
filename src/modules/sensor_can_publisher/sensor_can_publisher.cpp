/****************************************************************************
 *
 *   EKF2 innovation_test_ratio publisher + peer listener + leader election
 *
 ****************************************************************************/

#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/time.h>
#include <px4_platform_common/tasks.h>
#include <parameters/param.h>
#include <drivers/drv_hrt.h>

#include <uORB/uORB.h>
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/estimator_status.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/ekf_score.h>
#include <uORB/topics/leader_publishable_info.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/actuator_test.h>
//#include <uORB/topics/estimator_global_position.h>



#include <unistd.h>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <cstring>
#include <cstdlib>
#include <inttypes.h>
#include <time.h>
#include <poll.h>
#include <fcntl.h>
#include <errno.h>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "sensor_can_utils.h"
#include "sensor_can_rx.h"
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/board_common.h>
#include <perf/perf_counter.h>
#include <lib/systemlib/mavlink_log.h>

#define UDP_PORT 14560
#define MAX_RX_HISTORY 10
#define MAX_MSG_SIZE 128

enum : uint8_t {
	ETH_MSG_TEXT        = 0, // mensagem de texto livre (heartbeat/debug/"send" manual)
	ETH_MSG_EKF_SCORE   = 1, // payload binario com EkfScore (usado pra eleicao de lider)
	ETH_MSG_LEADER_INFO = 2, // payload binario com leader_publishable_info_s (odometria do lider)
};

struct EthernetMessage
{
	uint32_t sender_id;
	uint32_t counter;
	uint64_t timestamp;
	uint8_t  msg_type{ETH_MSG_TEXT};
	char data[MAX_MSG_SIZE];
};
orb_advert_t _mavlink_log_pub{nullptr};



/* forward declaration */
class SensorCanRx;

class SensorCanPublisher :
	public ModuleBase<SensorCanPublisher>
{

public:
	SensorCanPublisher(int max_iter) :
		_max_iter(max_iter){}
	int init()
	{
		_loop_perf = perf_alloc(PC_ELAPSED, MODULE_NAME": loop");

		param_t p_comm_id = param_find("SYS_PX4_COMM_ID");

		if (p_comm_id == PARAM_INVALID) {
			PX4_ERR("SYS_PX4_COMM_ID param not found");
			return -1;
		}

		param_get(p_comm_id, &_my_id);

		if (_my_id < 0 || _my_id > 255) {
			PX4_ERR("SYS_PX4_COMM_ID not set or invalid");
			PX4_WARN("Attempting to set SYS_PX4_COMM_ID from board GUID");
			char px4guid_fmt_buffer[PX4_GUID_FORMAT_SIZE];

			board_get_px4_guid_formated(px4guid_fmt_buffer, sizeof(px4guid_fmt_buffer));
			//PX4_INFO_RAW("PX4GUID: %s\n", px4guid_fmt_buffer);
			// 1. Encontrar o comprimento da string
			int len = strlen(px4guid_fmt_buffer);


				// 2. Apontar para o início dos últimos 6 dígitos
				char *last_six_str = &px4guid_fmt_buffer[len - 6];

				// 3. Converter de Hexadecimal (base 16) para Inteiro e limitar a 0..255
				int last_six_int = (int)strtol(last_six_str, NULL, 16);
				int32_t derived_id = static_cast<int32_t>(last_six_int & 0xFF);

				//PX4_INFO("Last 6 hex as INT: %d", last_six_int);
				param_set(p_comm_id, &derived_id);
				_my_id = derived_id;
				PX4_WARN("SYS_PX4_COMM_ID set to %d from board GUID", static_cast<int>(_my_id));


		}


		//char guid[PX4_GUID_FORMAT_SIZE];
		//if (board_get_px4_guid_formated(guid, sizeof(guid)) != 0) {
		//	PX4_ERR("Failed to get board GUID");
		//	return -1;
		//}
		//PX4_INFO("Board GUID: %s", guid);
		//PX4_INFO("PX4_COMM_ID = %ld", (long)_my_id);



		px4_sem_init(&peers_sem, 1, 1);
		px4_sem_init(&_manual_sem, 1, 1);

		//_rx = new SensorCanRx(_my_id);
		//_rx->init();
		//if (!_rx) {
		//	PX4_ERR("Failed to create RX");
		//	return -1;
		//}

		// NOTA: o socket e' criado dentro de run_loop(), que roda inteiramente
		// dentro da task dedicada deste modulo (spawnada via px4_task_spawn_cmd).
		// Antes isso rodava na work queue compartilhada hp_default, que nao tem
		// memoria reservada suficiente pra abrir um socket (ENOMEM) - por isso
		// o modulo virou uma task propria em vez de um work item.

		PX4_INFO("sensor_can_publisher init ok");

		return 0;
	}



	~SensorCanPublisher()
	{
		local_stop();
		perf_free(_loop_perf);


	}

	int setup_socket()
{
	_sock = socket(AF_INET, SOCK_DGRAM, 0);

	if (_sock < 0) {
		PX4_ERR("socket failed, errno=%d", errno);
		return -1;
	}

	int enable = 1;

	setsockopt(_sock,
			   SOL_SOCKET,
			   SO_BROADCAST,
			   &enable,
			   sizeof(enable));

	// Aumenta o buffer de envio do socket. Com o ritmo de broadcast do
	// nosso loop (originalmente 100Hz), o buffer padrao pode ser pequeno
	// demais e a fila de TX do driver ethernet enche rapido, gerando
	// EAGAIN. Isso da' mais folga - nao resolve throughput do driver em si,
	// mas ajuda a absorver picos.
	int sndbuf = 32768;
	setsockopt(_sock,
			   SOL_SOCKET,
			   SO_SNDBUF,
			   &sndbuf,
			   sizeof(sndbuf));

	struct sockaddr_in local{};

	local.sin_family = AF_INET;
	local.sin_port = htons(UDP_PORT);
	local.sin_addr.s_addr = INADDR_ANY;

	if (bind(_sock,
			 (sockaddr *)&local,
			 sizeof(local)) < 0) {
		PX4_ERR("bind failed, errno=%d", errno);
		return -1;
	}

	int flags = fcntl(_sock, F_GETFL, 0);
	fcntl(_sock, F_SETFL, flags | O_NONBLOCK);

	memset(&_broadcast_addr, 0, sizeof(_broadcast_addr));

	_broadcast_addr.sin_family = AF_INET;
	_broadcast_addr.sin_port = htons(UDP_PORT);
	_broadcast_addr.sin_addr.s_addr = inet_addr("192.168.0.255");
	PX4_INFO("Broadcast=%s",
         inet_ntoa(_broadcast_addr.sin_addr));
	PX4_INFO("Socket ready, fd=%d", _sock);
	send_broadcast("sensor_can_publisher started");

	return 0;
}

// Grava uma copia do pacote enviado com sucesso no historico de TX, pra
// "sensor_can_publisher messages" poder mostrar tudo que foi mandado, nao
// so' o que foi recebido.
void record_tx_history(const EthernetMessage &packet)
{
	_tx_history[_tx_history_index] = packet;

	_tx_history_index++;

	if (_tx_history_index >= MAX_RX_HISTORY) {
		_tx_history_index = 0;
	}
}

void send_broadcast(const char *msg)
{
	if (_sock < 0) {
		PX4_WARN("send_broadcast chamado sem socket valido (fd=%d)", _sock);
		return;
	}

	EthernetMessage packet{};

	packet.sender_id = _my_id;
	packet.counter = _tx_count;
	packet.timestamp = hrt_absolute_time();
	packet.msg_type = ETH_MSG_TEXT;

	strncpy(packet.data,
			msg,
			MAX_MSG_SIZE - 1);

	int ret = sendto(_sock,
		   &packet,
		   sizeof(packet),
		   0,
		   (sockaddr *)&_broadcast_addr,
		   sizeof(_broadcast_addr));

	PX4_INFO("sock=%d sendto=%d errno=%d", _sock, ret, errno);

	// So conta como TX real se o sendto realmente teve sucesso.
	if (ret >= 0) {
		_tx_count++;
		record_tx_history(packet);
	}
}

// Manda o EkfScore local via broadcast UDP. Isso substitui a troca de score
// que antes vinha via CAN bus (uORB ekf_score alimentado por sensor_can_rx) -
// agora a eleicao de lider inteira roda por cima da Ethernet.
void send_ekf_score_broadcast(const EkfScore &score)
{
	static_assert(sizeof(EkfScore) <= MAX_MSG_SIZE,
		      "EkfScore nao cabe no payload do EthernetMessage");

	if (_sock < 0) {
		return;
	}

	EthernetMessage packet{};

	packet.sender_id = _my_id;
	packet.counter = _tx_count;
	packet.timestamp = hrt_absolute_time(); // usado pelo peer pra calcular latencia
	packet.msg_type = ETH_MSG_EKF_SCORE;

	memcpy(packet.data, &score, sizeof(EkfScore));

	int ret = sendto(_sock,
			  &packet,
			  sizeof(packet),
			  0,
			  (sockaddr *)&_broadcast_addr,
			  sizeof(_broadcast_addr));

	if (ret >= 0) {
		_tx_count++;
		record_tx_history(packet);

	} else if (errno != EAGAIN) {
		PX4_WARN("sendto ekf_score falhou, sock=%d errno=%d", _sock, errno);
	}
}

// Manda a odometria do lider via broadcast UDP para as servas fundirem no EKF2.
void send_leader_info_broadcast(const leader_publishable_info_s &lpi)
{
	static_assert(sizeof(leader_publishable_info_s) <= MAX_MSG_SIZE,
		      "leader_publishable_info_s nao cabe no payload do EthernetMessage");

	if (_sock < 0) {
		return;
	}

	EthernetMessage packet{};

	packet.sender_id = _my_id;
	packet.counter = _tx_count;
	packet.timestamp = hrt_absolute_time();
	packet.msg_type = ETH_MSG_LEADER_INFO;

	memcpy(packet.data, &lpi, sizeof(leader_publishable_info_s));

	int ret = sendto(_sock,
			  &packet,
			  sizeof(packet),
			  0,
			  (sockaddr *)&_broadcast_addr,
			  sizeof(_broadcast_addr));

	if (ret >= 0) {
		_tx_count++;
		record_tx_history(packet);

	} else if (errno != EAGAIN) {
		PX4_WARN("sendto leader_info falhou, sock=%d errno=%d", _sock, errno);
	}
}

void receive_messages()
{
	if (_sock < 0) {
		return;
	}

	while (true) {

		EthernetMessage packet{};

		sockaddr_in src{};
		socklen_t len = sizeof(src);

		int ret = recvfrom(_sock,
						   &packet,
						   sizeof(packet),
						   0,
						   (sockaddr *)&src,
						   &len);

		if (ret < 0) {
			if (errno != EAGAIN) {
				PX4_INFO("recv errno=%d", errno);
			}
			break;
		}

		if (ret < static_cast<int>(sizeof(EthernetMessage))) {
			continue;
		}

		_rx_count++;

		_history[_history_index] = packet;

		_history_index++;

		if (_history_index >= MAX_RX_HISTORY) {
			_history_index = 0;
		}

		if (packet.sender_id == static_cast<uint32_t>(_my_id)) {
			// eco do proprio broadcast (a placa recebe o que ela mesma
			// manda). Ja contamos em _rx_count acima pra fins de debug,
			// mas nao processa como se fosse peer nem alimenta eleicao.
			continue;
		}

		if (packet.msg_type == ETH_MSG_EKF_SCORE) {
			EkfScore remote_score{};
			memcpy(&remote_score, packet.data, sizeof(EkfScore));
			process_incoming_ekf_score(packet.sender_id, remote_score, packet.timestamp);

		} else if (packet.msg_type == ETH_MSG_LEADER_INFO) {
			memcpy(&leader_info, packet.data, sizeof(leader_publishable_info_s));

			if (static_cast<int32_t>(packet.sender_id) == leader_id) {
				// Re-carimba com relogio local (sem PTP/NTP entre placas, o EKF2
				// rejeitaria amostras com timestamp_sample de outro relogio hrt).
				const uint64_t now = hrt_absolute_time();
				leader_info.timestamp = now;
				leader_info.timestamp_sample = now;
				_leader_publishable_info_pub.publish(leader_info);
			}

		} else {
			PX4_INFO("RX from %s id=%u cnt=%u msg=%s",
			 inet_ntoa(src.sin_addr),
			 (unsigned)packet.sender_id,
			 (unsigned)packet.counter,
			 packet.data);
		}
	}
}

	int print_status()
	{
	//px4_sem_wait(&_peers_sem);

	for (int i = 0; i < MAX_PEERS; i++) {
		int32_t id = peer_ids[i];
		if (id < 0) {
			continue;
		}
		peers[i].latency.print(id);
		float score = PX4_ISFINITE(peers[i].score.filtered_score)
			      ? peers[i].score.filtered_score
			      : compute_score(peers[i].score);
		PX4_INFO("Peer %ld | filt=%.3f raw=%.3f | vote=%ld conf=%ld ep=%lu",
			 (long)id,
			 (double)score,
			 (double)compute_score(peers[i].score),
			 (long)peers[i].score.voted_leader_id,
			 (long)peers[i].score.leader_id,
			 (unsigned long)peers[i].score.leader_epoch);
	}
	PX4_INFO("Consenso local | conf=%ld vote=%ld ep=%lu actuate=%s",
		 (long)_confirmed_leader_id,
		 (long)_voted_leader_id,
		 (unsigned long)_leader_epoch,
		 _can_actuate ? "YES" : "NO");
	return 0;
	//px4_sem_post(&_peers_sem);
	}



	void run_loop()
	{
		// Socket criado aqui, ja dentro da task dedicada deste modulo.
		// Diferente da work queue compartilhada (hp_default), essa task tem
		// memoria propria reservada, entao o socket() nao falha com ENOMEM.
		if (setup_socket() != 0) {
			PX4_ERR("Socket init failed inside run_loop()");
			return;
		}

		_socket_ready = true;

		while (!should_exit()) {
			perf_begin(_loop_perf);

			// Drena qualquer mensagem manual pendente (comando "send" via CLI),
			// enviando ela a partir daqui, no contexto correto do socket.
			if (_manual_pending) {
				char local_copy[MAX_MSG_SIZE];
				px4_sem_wait(&_manual_sem);
				strncpy(local_copy, _manual_msg, MAX_MSG_SIZE - 1);
				local_copy[MAX_MSG_SIZE - 1] = '\0';
				_manual_pending = false;
				px4_sem_post(&_manual_sem);

				send_broadcast(local_copy);
			}

			EkfScore self{};
			const uint64_t now = hrt_absolute_time();

			update_uorb_subs();

			// 1) Recebe pacotes pendentes dos peers e expurga nos inativos
			receive_messages();
			remove_stale_peers();

			// 2) Monta score local + aplica EMA assimetrica na origem
			montar_mensage(self);

			// 3) Consenso TMR com quorum 2-de-3, epoch, histerese/holdoff e step-down seguro
			update_consensus(self, now);

			// 4) Envia score filtrado + voto + lider confirmado + epoch em broadcast UDP
			send_ekf_score_broadcast(self);

			// 5) Apenas o lider confirmado que ainda vota em si mesmo transmite odometria e atua
			if (_can_actuate) {
				handle_leader_duties();
			}

			publish_ekf_score_uorb(self);
			_my_curr_score = self;

			if (leader_id != previous_leader_id) {
				PX4_INFO("LEADER CHANGE: %d -> %d (vote=%d ep=%lu act=%d)",
					 static_cast<int>(previous_leader_id),
					 static_cast<int>(leader_id),
					 static_cast<int>(_voted_leader_id),
					 (unsigned long)_leader_epoch,
					 _can_actuate ? 1 : 0);
				previous_leader_id = leader_id;
			}

			if (_max_iter >= 0 && ++_count >= _max_iter) {
				perf_end(_loop_perf);
				break;
			}

			perf_end(_loop_perf);

			usleep(20000); // 20ms (50Hz), 50ms (20Hz) - reduzido de 10ms (100Hz).
			// O ping de broadcast a 1Hz nao deu erro de sendto, mas a 100Hz
			// o driver ethernet dessa placa nao dava conta (EAGAIN
			// constante). 20Hz e' um ponto de partida mais seguro; se a
			// eleicao de lider aguentar esse ritmo, pode tentar baixar de
			// novo aos poucos (ex: 20ms/50Hz) e observar se o EAGAIN volta.
		}

		PX4_INFO("run_loop encerrando");

		if (_sock >= 0) {
			close(_sock);
			_sock = -1;
		}
	}





	void local_stop()
	{
		request_stop();

		// da' tempo pro run_loop() (rodando na task dedicada) notar
		// should_exit() e sair do while de forma limpa, fechando o socket
		// dele mesmo antes de a gente destruir o objeto.
		usleep(50000);

		px4_sem_destroy(&peers_sem);
		px4_sem_destroy(&_manual_sem);

		if (_sock >= 0) {
			close(_sock);
			_sock = -1;
		}

		//if (_rx) {
		//	delete _rx;
		//	_rx = nullptr;
		//}
	}

	int send_manual(const char *msg)
	{
		// IMPORTANTE: este metodo e' chamado a partir da task do NSH shell
		// (comando "sensor_can_publisher send ..."), que e' uma task
		// diferente da task dedicada do modulo onde o _sock foi criado.
		// Nao da' pra chamar sendto() direto aqui - o fd seria invalido
		// nesse contexto (mesmo erro EBADF que tinhamos antes). Em vez
		// disso, so' deixamos a mensagem "pendente" e quem manda de
		// verdade e' o run_loop(), rodando no contexto correto, na
		// proxima iteracao (ate 10ms de atraso).
		px4_sem_wait(&_manual_sem);
		strncpy(_manual_msg, msg, MAX_MSG_SIZE - 1);
		_manual_msg[MAX_MSG_SIZE - 1] = '\0';
		_manual_pending = true;
		px4_sem_post(&_manual_sem);
		return 0;
	}

	void update_uorb_subs(){

		if (_est_sub.updated()) {
			_est_sub.copy(&est);
		}

		if (_veh_sub.updated()) {
			_veh_sub.copy(&veh);
		}

		if (_lpos_sub.updated()) {
			_lpos_sub.copy(&lpos);
		}

		if (_gps_sub.updated()) {
			_gps_sub.copy(&gps);
		}
		if(_leader_publishable_info_sub.updated()) {
			_leader_publishable_info_sub.copy(&leader_info);
		}
		if(_veh_odm.updated()) {
			_veh_odm.copy(&odm);
		}
	}

	void montar_mensage(EkfScore &self){
		self.instance_id = _my_id;

		self.vel_test = est.vel_test_ratio;
		self.pos_test = est.pos_test_ratio;
		self.hgt_test = est.hgt_test_ratio;
		self.hdg_test = est.hdg_test_ratio;


		self.pos_var = lpos.eph;
		self.vel_var = lpos.evh;

		self.ekf_flags = est.solution_status_flags;
		self.nav_state = veh.nav_state;
		self.filtered_score = filter_local_score(compute_score(self));
		self.leader_id = _confirmed_leader_id;
		self.voted_leader_id = _voted_leader_id;
		self.leader_epoch = _leader_epoch;
		self.timestamp_utc = (_confirmed_leader_id >= 0) ? static_cast<uint64_t>(_confirmed_leader_id) : 0ULL;
	}

	// Chamado a partir de receive_messages() pra cada pacote ETH_MSG_EKF_SCORE
	// recebido via broadcast Ethernet. Substitui o antigo update_local_peers(),
	// que lia essa mesma informacao de topicos uORB alimentados via CAN bus.
	//
	// NOTA IMPORTANTE sobre a metrica "latency": nao da' pra medir latencia de
	// rede de verdade comparando send_timestamp (relogio hrt da placa REMOTA)
	// com rx_time (relogio hrt desta placa) - cada PX4 conta hrt_absolute_time()
	// a partir do proprio boot, sem nenhuma sincronizacao entre placas (sem
	// PTP/NTP). Por isso essa conta usa APENAS o relogio local: mede o
	// intervalo entre duas atualizacoes consecutivas vindas do mesmo peer, o
	// que e' uma medida valida de "frescor"/regularidade dos dados (deveria
	// ficar perto do periodo do loop, ~50ms, se nao tiver perda). Nao e'
	// latencia de propagacao de rede - pra isso precisaria de um protocolo
	// de ida-e-volta (RTT/2), que nao temos implementado ainda.
	void process_incoming_ekf_score(int32_t sender_id, const EkfScore &remote_score, uint64_t send_timestamp)
	{
		(void)send_timestamp; // nao usavel sem sincronizacao de relogio entre placas

		uint64_t rx_time = hrt_absolute_time();

		int idx = find_or_allocate_peer(sender_id);

		if (idx < 0) {
			// tabela de peers cheia (MAX_PEERS atingido)
			return;
		}

		PeerState &peer = peers[idx];
		bool has_previous_sample = (peer.last_rx != 0);
		uint64_t previous_rx = peer.last_rx;

		peer.score   = remote_score;
		peer.last_rx = rx_time;

		if (has_previous_sample) {
			uint64_t interval = rx_time - previous_rx; // intervalo local entre atualizacoes

			if (interval < 10000000) {
				peer.latency.update(interval);

			} else {
				peer.latency.lost_packages++;
			}
		}
	}

	float filter_local_score(float raw_score)
	{
		if (!_has_filtered_score || !PX4_ISFINITE(_filtered_score)) {
			_filtered_score = raw_score;
			_has_filtered_score = true;
		} else {
			// EMA assimetrica: reage rapido quando o EKF piora, suaviza quando melhora
			const float alpha = (raw_score > _filtered_score) ? EMA_ALPHA_UP : EMA_ALPHA_DOWN;
			_filtered_score = alpha * raw_score + (1.0f - alpha) * _filtered_score;
		}
		return _filtered_score;
	}

	static bool id_in_list(int32_t id, const int32_t *list, int count)
	{
		for (int i = 0; i < count; i++) {
			if (list[i] == id) {
				return true;
			}
		}
		return false;
	}

	static int32_t quantize_score(float score, float step)
	{
		if (!PX4_ISFINITE(score)) {
			return INT32_MAX;
		}

		const float scaled = score / step;

		if (scaled >= static_cast<float>(INT32_MAX - 1)) {
			return INT32_MAX - 1;
		}

		if (scaled <= static_cast<float>(INT32_MIN + 1)) {
			return INT32_MIN + 1;
		}

		return static_cast<int32_t>(lroundf(scaled));
	}

	static bool is_better_candidate(int32_t id_a, float score_a, int32_t id_b, float score_b, float quant_step)
	{
		const int32_t qa = quantize_score(score_a, quant_step);
		const int32_t qb = quantize_score(score_b, quant_step);

		if (qa != qb) {
			return qa < qb;
		}

		return id_a < id_b;
	}

	int32_t select_best_candidate(uint64_t now, const int32_t *alive_ids, const float *alive_scores, int n_alive,
				      int32_t reference_leader) const
	{
		int32_t best_id = alive_ids[0];
		float best_score = alive_scores[0];
		float cur_score = FLT_MAX;
		bool ref_alive = false;

		for (int i = 0; i < n_alive; i++) {
			if (alive_ids[i] == reference_leader) {
				cur_score = alive_scores[i];
				ref_alive = true;
			}

			if (i > 0 && is_better_candidate(alive_ids[i], alive_scores[i], best_id, best_score, TIE_EPS)) {
				best_id = alive_ids[i];
				best_score = alive_scores[i];
			}
		}

		if (reference_leader < 0 || !ref_alive) {
			return best_id;
		}

		if (best_id == reference_leader) {
			return reference_leader;
		}

		// Emergencia: lider atual degradou severamente -> ignora holdoff
		if (cur_score >= EMERGENCY_SCORE && best_score < (cur_score - EMERGENCY_MARGIN)) {
			return best_id;
		}

		// Se o lider atual esta saudavel (score abaixo do limiar), nao troca por
		// pequenas flutuacoes (ex.: servas com hdg_test artificialmente baixo via fusao EV).
		if (cur_score < HEALTHY_LEADER_THRESHOLD) {
			return reference_leader;
		}

		// Troca normal: exige margem de histerese + holdoff
		const bool holdoff_ok = (_last_leader_change_us == 0) || ((now - _last_leader_change_us) >= HOLDOFF_US);
		const bool margin_ok = best_score < (cur_score - HYSTERESIS_MARGIN);

		if (holdoff_ok && margin_ok) {
			return best_id;
		}

		return reference_leader;
	}

	// Consenso distribuido TMR (quorum_tmr):
	// - Avaliacao global deterministica sobre todos os nos vivos (sem dependencia de ordem de chegada)
	// - Sincronizacao de (leader_epoch, confirmed_leader_id) entre peers
	// - Quorum 2-de-3 (2-de-2 com 1 falha, 1-de-1 com 2 falhas)
	// - Histerese/holdoff aplicados apenas ao lider confirmado (sem deadlock)
	// - Step-down imediato (_can_actuate = confirmed == self && voted == self) anti-split-brain
	void update_consensus(EkfScore &self, uint64_t now)
	{
		int32_t alive_ids[MAX_PEERS + 1]{};
		float alive_scores[MAX_PEERS + 1]{};
		int n_alive = 0;

		alive_ids[n_alive] = _my_id;
		alive_scores[n_alive] = self.filtered_score;
		n_alive++;

		for (int i = 0; i < MAX_PEERS; i++) {
			if (peer_ids[i] < 0) {
				continue;
			}

			alive_ids[n_alive] = peer_ids[i];
			const float peer_raw = compute_score(peers[i].score);
			const float peer_filt = peers[i].score.filtered_score;
			alive_scores[n_alive] = (PX4_ISFINITE(peer_filt) && (peer_filt > 0.0f || peer_raw <= 0.0f))
						? peer_filt
						: peer_raw;
			n_alive++;
		}

		// 0. Se o lider confirmado caiu (timeout), invalida imediatamente
		if (_confirmed_leader_id >= 0 && !id_in_list(_confirmed_leader_id, alive_ids, n_alive)) {
			_confirmed_leader_id = -1;
		}

		// 1. Sincroniza (epoch, confirmed_leader_id) com peers vivos que ja tenham quorum mais recente
		for (int i = 0; i < MAX_PEERS; i++) {
			if (peer_ids[i] < 0) {
				continue;
			}

			const int32_t peer_confirmed = peers[i].score.leader_id;
			const uint32_t peer_epoch = peers[i].score.leader_epoch;

			if (peer_confirmed >= 0 && id_in_list(peer_confirmed, alive_ids, n_alive)) {
				if (peer_epoch > _leader_epoch || (peer_epoch == _leader_epoch && _confirmed_leader_id < 0)) {
					_confirmed_leader_id = peer_confirmed;
					_leader_epoch = peer_epoch;
					_last_leader_change_us = now;
					_last_quorum_us = now;
				}
			}
		}

		// 2. Calcula voto local
		if (_confirmed_leader_id >= 0) {
			_voted_leader_id = select_best_candidate(now, alive_ids, alive_scores, n_alive, _confirmed_leader_id);
		} else {
			// Sem lider confirmado (boot / queda / sem quorum): eleicao deterministica pura
			// com quantizacao suave (0.04) e desempate por menor ID para convergir em 1 ciclo.
			int32_t best_id = alive_ids[0];
			float best_score = alive_scores[0];

			for (int i = 1; i < n_alive; i++) {
				if (is_better_candidate(alive_ids[i], alive_scores[i], best_id, best_score, NO_LEADER_QUANT_STEP)) {
					best_id = alive_ids[i];
					best_score = alive_scores[i];
				}
			}

			_voted_leader_id = best_id;
		}

		// 3. Contabiliza votos dos nos vivos e verifica quorum (3->2, 2->2, 1->1)
		const int quorum = (n_alive / 2) + 1;
		int32_t quorum_winner = -1;

		for (int k = 0; k < n_alive; k++) {
			const int32_t cid = alive_ids[k];
			int votes = (_voted_leader_id == cid) ? 1 : 0;

			for (int i = 0; i < MAX_PEERS; i++) {
				if (peer_ids[i] >= 0 && peers[i].score.voted_leader_id == cid) {
					votes++;
				}
			}

			if (votes >= quorum && (quorum_winner < 0 || cid < quorum_winner)) {
				quorum_winner = cid;
			}
		}

		if (quorum_winner >= 0) {
			if (quorum_winner != _confirmed_leader_id) {
				_confirmed_leader_id = quorum_winner;
				_leader_epoch++;
				_last_leader_change_us = now;
			}
			_last_quorum_us = now;
		} else if (_last_quorum_us > 0 && (now - _last_quorum_us) > QUORUM_HOLD_US) {
			// Sem quorum por muito tempo: invalida lider para forcar reeleicao deterministica
			_confirmed_leader_id = -1;
		}

		leader_id = _confirmed_leader_id;
		_can_actuate = (_confirmed_leader_id == _my_id && _voted_leader_id == _my_id);

		// Atualiza o pacote local antes do broadcast UDP
		self.leader_id = _confirmed_leader_id;
		self.voted_leader_id = _voted_leader_id;
		self.leader_epoch = _leader_epoch;
		self.timestamp_utc = (_confirmed_leader_id >= 0) ? static_cast<uint64_t>(_confirmed_leader_id) : 0ULL;
	}

	void handle_leader_duties(){
		if (odm.timestamp == 0) {
			return;
		}

		msg_lpi.instance_id = _my_id;
		msg_lpi.timestamp = hrt_absolute_time();
		msg_lpi.timestamp_sample = odm.timestamp_sample;
		msg_lpi.pose_frame     = odm.pose_frame;
		msg_lpi.velocity_frame = odm.velocity_frame;
		for (int i = 0; i < 3; i++) {
			msg_lpi.position[i] = odm.position[i];
		}
		for (int i = 0; i < 4; i++) {
			msg_lpi.q[i] = odm.q[i];
		}
		for (int i = 0; i < 3; i++) {
			msg_lpi.velocity[i]         = odm.velocity[i];
			msg_lpi.angular_velocity[i] = odm.angular_velocity[i];
		}
		// variances
		for (int i = 0; i < 3; i++) {
			msg_lpi.position_variance[i]    = odm.position_variance[i];
			msg_lpi.orientation_variance[i] = odm.orientation_variance[i];
			msg_lpi.velocity_variance[i]    = odm.velocity_variance[i];
		}
		msg_lpi.reset_counter = odm.reset_counter;
		msg_lpi.quality       = 1;//odm.quality;
		// Envia para as servas via Ethernet; nao publica no uORB local do lider
		// para evitar que o proprio EKF2 do lider funda sua propria odometria.
		send_leader_info_broadcast(msg_lpi);
	}

	int32_t get_my_id() const {
		return _my_id;
	}

	float get_my_curr_score() const {

		return _has_filtered_score ? _filtered_score : compute_score(_my_curr_score);

	}

	int32_t get_leader_id() const {
		return leader_id;
	}

	void publish_ekf_score_uorb(const EkfScore &self)
	{

		msg_ekfs.timestamp = hrt_absolute_time();

		msg_ekfs.instance_id = self.instance_id;

		msg_ekfs.vel_test = self.vel_test;
		msg_ekfs.pos_test = self.pos_test;
		msg_ekfs.hgt_test = self.hgt_test;
		msg_ekfs.hdg_test = self.hdg_test;

		msg_ekfs.pos_var = self.pos_var;
		msg_ekfs.vel_var = self.vel_var;

		msg_ekfs.ekf_flags = self.ekf_flags;
		msg_ekfs.nav_state = self.nav_state;

		// Step-down seguro para o ControlAllocator: se este no era lider confirmado
		// mas ja votou em outro (degradou), publica -1 imediatamente para ceder os ESCs.
		const int32_t actuation_leader_id = (_confirmed_leader_id == _my_id && !_can_actuate)
						    ? -1
						    : _confirmed_leader_id;

		msg_ekfs.timestamp_utc = (actuation_leader_id >= 0) ? static_cast<uint64_t>(actuation_leader_id) : 0ULL;
		msg_ekfs.leader_id = actuation_leader_id;

		_ekf_score_pub.publish(msg_ekfs);
	}

	void remove_stale_peers()
	{
	uint64_t now = hrt_absolute_time();

	for (int i = 0; i < MAX_PEERS; i++) {

		if (peer_ids[i] < 0) {
		continue;
		}

		uint64_t age = now - peers[i].last_rx;

		if (age > PEER_TIMEOUT_US) {

		PX4_WARN("Peer %" PRId32 " timed out (%.2f ms)",
			peer_ids[i],
			(double)age / 1000.0);

		peer_ids[i] = -1;
		peers[i] = PeerState{};

		}
	}
	}

	void test_esc(float value, float duration_s)
{
	actuator_test_s msg{};
	msg.timestamp = hrt_absolute_time();

	// motor 1 (pode parametrizar depois)
	msg.function = actuator_test_s::FUNCTION_MOTOR1;
	// motor 2 ESC ATUAL TA COM ID = 2
	msg.function = actuator_test_s::FUNCTION_MOTOR1 +1;

	msg.value = value;

	if (duration_s <= 0.f) {
		msg.action = actuator_test_s::ACTION_RELEASE_CONTROL;
		msg.timeout_ms = 0;

	} else {
		msg.action = actuator_test_s::ACTION_DO_CONTROL;
		msg.timeout_ms = (int)(duration_s * 1000.f);

		// limite de segurança igual ao PX4
		if (msg.timeout_ms > 3000) {
			msg.timeout_ms = 3000;
		}
	}

	PX4_INFO("TEST_ESC -> value: %.2f | duration: %.2f s", (double)value, (double)duration_s);

	_actuator_test_pub.publish(msg);
}
// Helper reutilizado por print_messages() pra imprimir uma entrada de
// historico (RX ou TX), decodificando o payload certo conforme o msg_type.
static void print_history_entry(int idx, const EthernetMessage &m)
{
	if (m.msg_type == ETH_MSG_EKF_SCORE) {
		EkfScore s{};
		memcpy(&s, m.data, sizeof(EkfScore));

		PX4_INFO("[%d] id=%u cnt=%u ekf_score inst=%ld filt=%.3f vote=%ld conf=%ld ep=%lu",
				 idx,
				 static_cast<unsigned>(m.sender_id),
				 static_cast<unsigned>(m.counter),
				 (long)s.instance_id,
				 (double)s.filtered_score,
				 (long)s.voted_leader_id,
				 (long)s.leader_id,
				 (unsigned long)s.leader_epoch);

	} else if (m.msg_type == ETH_MSG_LEADER_INFO) {
		leader_publishable_info_s lpi{};
		memcpy(&lpi, m.data, sizeof(leader_publishable_info_s));

		PX4_INFO("[%d] id=%u cnt=%u leader_info inst=%ld pos=(%.2f,%.2f,%.2f)",
				 idx,
				 static_cast<unsigned>(m.sender_id),
				 static_cast<unsigned>(m.counter),
				 (long)lpi.instance_id,
				 (double)lpi.position[0],
				 (double)lpi.position[1],
				 (double)lpi.position[2]);

	} else {
		PX4_INFO("[%d] id=%u cnt=%u msg=%s",
				 idx,
				 static_cast<unsigned>(m.sender_id),
				 static_cast<unsigned>(m.counter),
				 m.data);
	}
}

int print_messages()
{
	PX4_INFO("TX=%u RX=%u",
         static_cast<unsigned>(_tx_count),
         static_cast<unsigned>(_rx_count));

	PX4_INFO("--- enviado (TX) ---");
	for (int i = 0; i < MAX_RX_HISTORY; i++) {
		const EthernetMessage &m = _tx_history[i];

		if (m.timestamp == 0) {
			continue;
		}

		print_history_entry(i, m);
	}

	PX4_INFO("--- recebido (RX) ---");
	for (int i = 0; i < MAX_RX_HISTORY; i++) {

		const EthernetMessage &m = _history[i];

		if (m.timestamp == 0) {
			continue;
		}

		print_history_entry(i, m);
	}

	return 0;
}

private:
	int _max_iter{-1};
	int _count{0};

	int32_t _my_id{-1};
	static constexpr uint64_t PEER_TIMEOUT_US      = 100000; // 100 ms
	static constexpr uint64_t HOLDOFF_US           = 250000; // 250 ms entre trocas normais
	static constexpr uint64_t QUORUM_HOLD_US       = 60000;  // 60 ms sem quorum antes de forcar reeleicao
	static constexpr float    EMA_ALPHA_UP             = 0.85f;  // reacao rapida na degradacao
	static constexpr float    EMA_ALPHA_DOWN           = 0.25f;  // suavizacao na recuperacao
	static constexpr float    HEALTHY_LEADER_THRESHOLD = 0.35f;  // lider abaixo disso e saudavel (evita carrossel por EV)
	static constexpr float    HYSTERESIS_MARGIN        = 0.10f;  // margem minima para desafiar lider degradado
	static constexpr float    EMERGENCY_SCORE          = 0.75f;  // acima disso, ignora holdoff
	static constexpr float    EMERGENCY_MARGIN     = 0.02f;
	static constexpr float    TIE_EPS              = 1e-4f;
	static constexpr float    NO_LEADER_QUANT_STEP = 0.04f;  // quantizacao na eleicao sem lider


	SensorCanRx *_rx{nullptr};
	leader_publishable_info_s msg_lpi{};
	ekf_score_s msg_ekfs{};
	/* uORB */
	uORB::Subscription _est_sub{ORB_ID(estimator_status)};
	uORB::Subscription _veh_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _lpos_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _gps_sub{ORB_ID(sensor_gps)};
	uORB::Subscription _veh_odm{ORB_ID(vehicle_odometry)};
	//uORB::Subscription _global_pos_sub{ORB_ID(estimator_global_position)};


	uORB::Publication<ekf_score_s> _ekf_score_pub{ORB_ID(ekf_score)};
	uORB::Publication<leader_publishable_info_s> _leader_publishable_info_pub{ORB_ID(leader_publishable_info)};
	uORB::Publication<actuator_test_s> _actuator_test_pub{ORB_ID(actuator_test)};
	uORB::Subscription _leader_publishable_info_sub{ORB_ID(leader_publishable_info)};

	/* cache */
	estimator_status_s est{};
	vehicle_status_s veh{};
	vehicle_local_position_s lpos{};
	sensor_gps_s gps{};
	vehicle_odometry_s odm{};
	//estimator_global_position_s global_pos{};
	leader_publishable_info_s leader_info{};

	int32_t leader_id{-1};
	int32_t previous_leader_id{-1};
	int32_t _confirmed_leader_id{-1};
	int32_t _voted_leader_id{-1};
	uint32_t _leader_epoch{0};
	uint64_t _last_leader_change_us{0};
	uint64_t _last_quorum_us{0};
	float _filtered_score{0.0f};
	bool _has_filtered_score{false};
	bool _can_actuate{false};
	perf_counter_t _loop_perf{nullptr};
	EkfScore _my_curr_score{};
	bool _socket_ready{false};

	/* mensagem manual pendente: escrita pela task do CLI (send_manual),
	 * consumida e enviada pela task da work queue (Run) */
	px4_sem_t _manual_sem;
	bool _manual_pending{false};
	char _manual_msg[MAX_MSG_SIZE]{};

	static constexpr int MAX_EKF_INSTANCES = 3;

	// NOTA: as subscriptions uORB multi-instancia (_ekf_score_subs /
	// _leader_publishable_info_subs) que existiam aqui foram removidas.
	// Elas alimentavam a eleicao de lider com dados vindos via CAN bus
	// (sensor_can_rx). Agora o score dos peers chega via broadcast
	// Ethernet e e' processado em process_incoming_ekf_score(), chamado
	// de dentro de receive_messages().

	int _sock{-1};
	uint32_t _tx_count{0};
	uint32_t _rx_count{0};
	EthernetMessage _history[MAX_RX_HISTORY]{};
	int _history_index{0};

	EthernetMessage _tx_history[MAX_RX_HISTORY]{};
	int _tx_history_index{0};
	struct sockaddr_in _broadcast_addr{};


};







static SensorCanPublisher *g_instance{nullptr};

/* Trampolim executado dentro da task dedicada spawnada por px4_task_spawn_cmd.
 * g_instance ja foi alocado e inicializado (init()) pela task que processou
 * o comando "start" antes de spawnar essa task - so' falta rodar o loop
 * principal (que abre o socket e fica nele) no contexto certo. */
static int sensor_can_publisher_task_main(int argc, char *argv[])
{
	if (g_instance) {
		g_instance->run_loop();
	}

	return 0;
}

extern "C" __EXPORT int sensor_can_publisher_main(int argc, char *argv[])
{
	if (argc < 2) {
		PX4_INFO("Usage: sensor_can_publisher {start|stop|status|listen <instance>|}");
		return -1;
	}

	if (!strcmp(argv[1], "start")) {
		if (argc < 3) {
			PX4_ERR("missing max_iter");
			return -1;
		}

		int max_iter = std::atoi(argv[2]);

		for (int i = 3; i < argc; i++) {
			if (!strcmp(argv[i], "-v") || !strcmp(argv[i], "--verbose")) {
				verbose = true;
			}
		}

		if (!g_instance) {
			g_instance = new SensorCanPublisher(max_iter);

			if (!g_instance) {
				PX4_ERR("alloc failed");
				return -1;
			}

			if (g_instance->init() != 0) {
				delete g_instance;
				g_instance = nullptr;
				return -1;
			}

			int task_id = px4_task_spawn_cmd("sensor_can_publisher",
							  SCHED_DEFAULT,
							  SCHED_PRIORITY_DEFAULT,
							  2048,
							  (px4_main_t)&sensor_can_publisher_task_main,
							  nullptr);

			if (task_id < 0) {
				PX4_ERR("task spawn failed");
				delete g_instance;
				g_instance = nullptr;
				return -1;
			}
		}


		return 0;
	}

	if (!strcmp(argv[1], "send")) {

	if (!g_instance) {
		PX4_ERR("module not running");
		return -1;
	}

	if (argc < 3) {
		PX4_ERR("Usage: sensor_can_publisher send <msg>");
		return -1;
	}

	return g_instance->send_manual(argv[2]);
}

if (!strcmp(argv[1], "messages")) {

	if (!g_instance) {
		PX4_ERR("module not running");
		return -1;
	}

	return g_instance->print_messages();
}

	if (!strcmp(argv[1], "stop")) {
		if (g_instance) {
			PX4_INFO("Stopping sensor_can_publisher");
			delete g_instance; //delete já invoca o destrutor.
			g_instance = nullptr;
		} else {
			PX4_WARN("sensor_can_publisher not running");
		}

		return 0;
	}


	if (!strcmp(argv[1], "status")) {
		if (g_instance) {
			PX4_INFO("sensor_can_publisher is running");
			g_instance->print_status();
			PX4_INFO("Eu: %ld| Meu Score: %.3f | Lider Atual: %ld", (long)g_instance->get_my_id(), (double)g_instance->get_my_curr_score(), (long)g_instance->get_leader_id());
		} else {
			PX4_INFO("sensor_can_publisher is stopped");

		}
		return 0;
	}

	if (!strcmp(argv[1], "listen")) {
		if (argc < 3) {
			PX4_ERR("Usage: sensor_can_publisher listen <instance>");
			return -1;
		}

		int instance = std::atoi(argv[2]);

		return listen_ekf_score_instance(instance);
	}

	if (!strcmp(argv[1], "test_esc")) {

		if (!g_instance) {
			PX4_ERR("module not running");
			return -1;
		}

		if (argc < 4) {
			PX4_ERR("Usage: sensor_can_publisher test_esc <value -1..1> <time_s>");
			return -1;
		}

		float value = atof(argv[2]);
		float time_s = atof(argv[3]);

		// clamp por segurança
		if (value > 1.0f) value = 1.0f;
		if (value < -1.0f) value = -1.0f;

		if (time_s < 0.f) time_s = 0.f;

		g_instance->test_esc(value, time_s);

		return 0;
	}


	PX4_ERR("Unknown command");
	return -1;
}
