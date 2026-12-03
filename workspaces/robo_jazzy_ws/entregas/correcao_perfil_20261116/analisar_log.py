import sys,json,collections,re,time
from pathlib import Path
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/ferramentas/analise')
from ler_mcap_parcial import mensagens
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
p=Path(__file__).parent;rows=[];count=collections.Counter();goals=collections.defaultdict(collections.Counter);cls={}
for top,typ,ts,data in mensagens('/home/marcos/bags/giro_abertura_16-11_20261116_100316_118547/bag/bag_0.mcap',{'/rosout','/destravar/estado'}):
 cls.setdefault(typ,get_message(typ));m=deserialize_message(data,cls[typ]);t=ts/1e9
 if top=='/destravar/estado':rows.append({'t':t,'node':top,'text':m.data});continue
 if m.name not in ('alinhador_passagem','destravar','bt_navigator','controller_server','collision_monitor'):continue
 rows.append({'t':t,'node':m.name,'text':m.msg})
 if 'observacao: passagem confirmada; sem transferencia' in m.msg:
  count['passagem_confirmada_sem_transferencia']+=1
  g=re.search('goal=([^ ]+)',m.msg)
  if g:goals[g.group(1)]['sem_transferencia']+=1
 if 'SUPERVISOR' in m.msg and 'TRANSFERENCIA' in m.msg:count['transferencias']+=1
 if 'NAV2_PRINCIPAL: goal terminou:' in m.msg:count[m.msg]+=1
 if 'Latest source and current collision' in m.msg:count['scans_antigos']+=1
 if 'DESTRAVAR: DECISAO:' in m.msg:count['decisoes_destravar']+=1
(p/'rosout.jsonl').write_text(''.join(json.dumps(x,ensure_ascii=False)+'\n' for x in rows));summary={'counts':dict(count),'goals':{k:dict(v) for k,v in goals.items()},'messages':len(rows)};(p/'resumo_bag.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
