# START deslocado — comparação com os scans originais (16/11, ~12:00)

- `exportar_dataset.cpp` (v1) abortava porque `karto::Dataset::LoadFromFile` não registra os lasers no
  `SensorManager` (só `Dataset::Add` registra) e `GetLaserRangeFinder()` lança "not registered".
  `exportar_dataset_v2.cpp` registra os lasers após carregar e captura a exceção. O `.data` foi só lido.
  `primeiros_scans.json` (v1, vazio) continua inválido; usar `scans_start_v2.json`.
- Dataset `~/mapas/arena_11-11_1938.data`: 978 scans, 1 laser ('Custom Described Lidar'),
  offset (0.330, 0.005, 0) = `lidar.yaml` / launch atual. Referência do laser igual.
  O scan 1 está em (0,0,0); o START salvo (0.018,-0.007) é a pose do robô no fim do mapeamento.
- `scan_apos_start.npz` (scan atual, após reset) casado contra 3 grupos independentes de scans originais
  (início 1–23, meio 280–296, fim 950–978), busca em grade x,y,yaw:
  - melhor pose: (-0.02, +0.28, -0.5°) / (-0.02, +0.25, +0.5°) / (-0.03, +0.27, -0.5°); mediana 0,7–1,1 cm;
  - START salvo: mediana 16–20 cm (12–17 % dos pontos a < 5 cm);
  - pose do SLAM (-0.018, 0.266): mediana 1,7–3,7 cm.
- Conclusão (medida): o scan atual concorda com a estimativa do SLAM, não com o START salvo. O robô
  estava ~27 cm à esquerda (+y no mapa) da origem do mapeamento quando o scan foi tirado. Como as três épocas
  concordam e o offset do laser é o mesmo, a hipótese de erro na referência do laser fica descartada.
  Mudança no ambiente também é improvável, porque o deslocamento é uniforme em todas as paredes.
- Hipótese (não medida): o reposicionamento manual deixou o robô ~27 cm de lado; a marca física do START
  e a origem do mapeamento não coincidem. Conferir a marca no chão antes de decidir; não regravar o START.
