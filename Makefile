COMPOSE := docker compose --env-file .env -f docker/compose.yaml
ONROBOT_CONNECTION_TYPE ?= serial
ONROBOT_DEVICE ?= /tmp/ttyUR
ONROBOT_IP ?= 192.168.1.1
ONROBOT_PORT ?= 502
CBF_VOLUMES ?= true
CBF_VOLUMES_GAZEBO ?= false
RVIZ_HIDE_DISPLAYS ?= false

.PHONY: init configure-real diagnose build shell check gui-auth sim tile-windows test-cbf-motion real down

init:
	@./scripts/sync_env.sh

configure-real: init
	@if [ -z "$(ROBOT_IP)" ]; then \
		echo "ERRO: informe o IP do UR, por exemplo:"; \
		echo "  make configure-real ROBOT_IP=192.168.0.10"; \
		exit 1; \
	fi
	@./scripts/sync_env.sh .env .env.example \
		"ROBOT_IP=$(ROBOT_IP)" \
		"ONROBOT_CONNECTION_TYPE=$(ONROBOT_CONNECTION_TYPE)" \
		"ONROBOT_DEVICE=$(ONROBOT_DEVICE)" \
		"ONROBOT_IP=$(ONROBOT_IP)" \
		"ONROBOT_PORT=$(ONROBOT_PORT)"

diagnose: init
	@echo "Projeto: $(CURDIR)"
	@echo "Dockerfile: $$(realpath docker/Dockerfile)"
	@echo "Imagem: $$($(COMPOSE) --profile dev config --images)"
	@grep -n -E 'UR_SIMULATION_GZ_COMMIT|ONROBOT_DESCRIPTION_COMMIT|ONROBOT_DRIVER_COMMIT|apt-get update|existing_group|groupadd --gid' docker/Dockerfile

build: init
	$(COMPOSE) --profile dev build ur_cbf_dev

shell: init
	CBF_VOLUMES="$(CBF_VOLUMES)" \
	CBF_VOLUMES_GAZEBO="$(CBF_VOLUMES_GAZEBO)" \
	RVIZ_HIDE_DISPLAYS="$(RVIZ_HIDE_DISPLAYS)" \
	$(COMPOSE) --profile dev run --rm ur_cbf_dev

check: init
	$(COMPOSE) --profile dev run --rm ur_cbf_dev ./scripts/check_system.sh

gui-auth:
	@if [ -z "$${DISPLAY:-}" ]; then \
		echo "ERRO: DISPLAY nao esta definido no host."; \
		echo "Inicie uma sessao grafica X11/XWayland antes de executar make sim."; \
		exit 1; \
	fi
	@if ! command -v xhost >/dev/null 2>&1; then \
		echo "ERRO: comando xhost nao encontrado no host."; \
		echo "Instale-o com: sudo apt install x11-xserver-utils"; \
		exit 1; \
	fi
	@if ! xhost +SI:localuser:"$$(id -un)" >/dev/null; then \
		echo "ERRO: nao foi possivel autorizar o usuario local no servidor X."; \
		exit 1; \
	fi
	@echo "Acesso grafico X11 autorizado para o usuario $$(id -un)."

sim: init gui-auth
	# A simulacao usa o workspace montado do host; reconstrua-o para que
	# novos arquivos instalados (por exemplo, mundos Xacro) sejam visiveis.
	AUTO_BUILD=never $(COMPOSE) --profile dev run --rm ur_cbf_dev colcon build --symlink-install
	CBF_VOLUMES="$(CBF_VOLUMES)" \
	CBF_VOLUMES_GAZEBO="$(CBF_VOLUMES_GAZEBO)" \
	RVIZ_HIDE_DISPLAYS="$(RVIZ_HIDE_DISPLAYS)" \
	AUTO_BUILD=never $(COMPOSE) --profile sim up ur_cbf_sim

tile-windows:
	@./scripts/tile_sim_windows.sh

test-cbf-motion: init
	@if [ -f /.dockerenv ]; then \
		echo "ERRO: execute 'make test-cbf-motion' no terminal do host, nao dentro de 'make shell'."; \
		exit 1; \
	fi
	$(COMPOSE) --profile dev run --rm ur_cbf_dev ./scripts/test_cbf_volume_motion.sh

real: init
	$(COMPOSE) --profile real up ur_cbf_real

down:
	$(COMPOSE) --profile dev --profile sim --profile real down --remove-orphans
