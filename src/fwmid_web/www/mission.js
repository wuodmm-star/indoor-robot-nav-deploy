/* Ordered patrol editor. Publishing configure never starts robot motion. */
(function () {
  let points = [], dirty = false, loadedRevision = null, pending = null, message = '';
  const names = {seen:'待确认',pending:'待抓',active:'处理中',retry:'等待复查',completed:'已完成',failed:'失败',rejected:'已过滤',observed:'只观察',cleared:'复查未发现 · 已清除'};
  const colors = {seen:'#a855f7',pending:'#eab308',active:'#2563eb',retry:'#f97316',completed:'#16a34a',failed:'#dc2626',rejected:'#94a3b8',observed:'#a855f7'};
  const inZone = (z,x,y) => z && z[0]<=x && x<=z[1] && z[2]<=y && y<=z[3];
  const element = (tag,text) => { const e=document.createElement(tag); if(text!=null)e.textContent=text; return e; };
  function renderPoints() {
    const rows=points.map((p,i)=>{
      const row=element('div');row.className='row';
      row.append(element('span',`P${i+1}  (${p[0].toFixed(2)}, ${p[1].toFixed(2)})`));
      const up=element('button','上移'),del=element('button','删除');up.disabled=i===0;
      up.onclick=()=>{[points[i-1],points[i]]=[points[i],points[i-1]];changed();};
      del.onclick=()=>{points.splice(i,1);changed();};row.append(up,del);return row;
    });
    $('pm_points').replaceChildren(...rows);
  }
  function changed(){dirty=true;message='草稿已修改，保存后才会用于下一次巡逻';renderPoints();update();draw();}
  function addPoint(x,y){
    if(!inZone(S.zoneSaved,x,y)){message='这个点不在已下发的操作区内，请先画区或在区内点选';update();return;}
    if(points.length>=200){message='最多保存 200 个巡逻点';update();return;}
    window.showRegionOverlays?.();
    points.push([+x.toFixed(3),+y.toFixed(3)]);changed();
  }
  function send(op){
    if(!ros?.isConnected||!T.mission){message='机器人指令连接未建立';update();return;}
    if(S.trash?.mission?.running){message='请先暂停/停止当前任务，等待收尾后再保存';update();return;}
    if(op==='configure'&&(!points.length||points.some(p=>!inZone(S.zoneSaved,...p)))){message='请在当前操作区内至少设置一个巡逻点';update();return;}
    const id=Date.now().toString(36)+Math.random().toString(36).slice(2,6);
    pending={id,op,at:Date.now()};message='正在保存，等待机器人确认…';
    T.mission.publish({data:JSON.stringify({op,id,zone:S.zoneSaved,waypoints:points})});update();
  }
  function update(){
    const m=S.trash?.mission||{},ack=S.trash?.mission_ack;
    if(pending&&ack?.id===pending.id){message=ack.message; if(ack.ok){dirty=false;loadedRevision=null;}pending=null;}
    if(pending&&Date.now()-pending.at>10000){message='保存未收到确认，请检查连接后重试；不会自动启动';pending=null;}
    if(!dirty&&!pending&&m.revision!==loadedRevision){points=(m.waypoints||[]).map(p=>p.slice());loadedRevision=m.revision;renderPoints();}
    const inside=m.current_inside===true?'当前位置在区域内':m.current_inside===false?'当前位置在区域外，启动后先入区':'等待有效定位';
    $('pm_status').textContent=(m.enabled?`手动点位模式 · ${inside} · 已完成 ${m.next_index||0}/${(m.waypoints||[]).length} 点`:'还没保存巡逻路径点（开始前要先保存）')+(message?' · '+message:'')+(dirty?' · 未保存':'');
    if(m.storage_error)$('pm_status').textContent+=' · 保存异常：'+m.storage_error;
    $('pm_save').disabled=!!pending||!!m.running;
    if(m.enabled){$('t_start').title='从当前位置按保存顺序执行巡逻点；重新开始会重置进度';$('t_resume').title='从未完成的巡逻点继续，保留垃圾队列';$('t_stop').title='停止当前任务；点位和队列保留，可继续';$('t_pause').disabled=!m.running;$('t_resume').disabled=!!m.running||!(m.waypoints||[]).length;
      $('z_sess').textContent='手动巡逻：点位和队列由机器人执行，网页关闭不影响任务。';}
    else{$('t_pause').disabled=true;$('t_resume').disabled=true;$('z_sess').textContent='还没保存巡逻路径点：先画操作区、点途经点、保存到机器人，再开始。';}
    const tasks=S.trash?.task_queue||[];
    $('pm_queue_status').textContent=`${tasks.length} 个目标 · ${tasks.filter(q=>['pending','active','retry'].includes(q.status)).length} 个待处理`+(S.trash?.queue_error?' · 保存失败：'+S.trash.queue_error:'');
    $('pm_queue').replaceChildren(...tasks.map(q=>{
      const row=element('div');row.style.cssText='padding:7px 0;border-bottom:1px solid var(--border)';
      const b=element('b',`${q.id} · ${q.label} · ${names[q.status]||q.status}`);b.style.color=colors[q.status]||'#888';
      const p=element('div',`(${q.x.toFixed(2)}, ${q.y.toFixed(2)})${q.hits!=null?' · 观测 '+q.hits+' 次':''} · 抓取尝试 ${q.attempts}/3${q.review_failures?' · 回访未完成 '+q.review_failures+' 次':''} · ${q.reason||''}`);p.style.fontSize='12px';
      row.append(b,p);row.onclick=()=>{S.view.cx=q.x;S.view.cy=q.y;draw();};row.title='点击在地图中定位';row.style.cursor='pointer';return row;
    }));
  }
  function drawOverlay(){
    if(points.length&&!window.regionOverlaysHidden){
      ctx.strokeStyle=dirty?'#a855f7':'#2563eb';ctx.lineWidth=2;ctx.setLineDash([5,4]);ctx.beginPath();
      const begin=!dirty&&S.trash?.mission?.enabled?(S.trash.mission.next_index||0):0;
      if(S.pose){const [x,y]=w2s(S.pose.x,S.pose.y);ctx.moveTo(x,y);}
      points.slice(begin).forEach((p,i)=>{const [x,y]=w2s(...p);if(i||S.pose)ctx.lineTo(x,y);else ctx.moveTo(x,y);});ctx.stroke();ctx.setLineDash([]);
      points.forEach((p,i)=>dotAt(...p,dirty?'#a855f7':'#2563eb','P'+(i+1)));
    }
    (S.trash?.task_queue||[]).filter(q=>q.status!=='cleared').forEach(q=>dotAt(q.x,q.y,colors[q.status]||'#888',`${q.label} ${names[q.status]||q.status} #${q.id.slice(0,4)}`));
  }
  function canStart(){
    if(dirty||pending){message='请先保存草稿并等待确认，再开始巡逻';update();return false;}
    if(S.trash?.mission?.running){message='任务正在执行';update();return false;}
    return true;
  }
  $('pm_undo').onclick=()=>{points.pop();changed();};
  $('pm_clear').onclick=()=>{points=[];changed();};
  $('pm_save').onclick=()=>send('configure');
  function resetDraft(){points=[];dirty=false;pending=null;loadedRevision=null;message='操作区已删除，请先重新画区';renderPoints();update();}
  window.PatrolMission={addPoint,update,draw:drawOverlay,canStart,resetDraft};update();draw();
})();
