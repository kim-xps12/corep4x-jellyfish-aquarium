const $=s=>document.querySelector(s)
const video=$('video'), canvas=$('canvas'), ctx=canvas.getContext('2d')
let last=-1
function sample(){
  let n=Math.floor(video.currentTime*10)
  if(!canvas.hidden && n!==last && video.readyState>=2){
    ctx.drawImage(video,0,0)
    last=n
  }
  if(!video.paused)requestAnimationFrame(sample)
}
video.onplay=()=>{ $('#play').textContent='Ⅱ'; $('#play').ariaLabel='一時停止'; sample() }
video.onpause=()=>{ $('#play').textContent='▶'; $('#play').ariaLabel='再生' }
$('#play').onclick=()=>video.paused?video.play():video.pause()
if(matchMedia('(prefers-reduced-motion: reduce)').matches){video.autoplay=false;video.pause()}
if(video.paused)video.onpause()
else video.onplay()
for(const id of ['slow','fast'])$('#'+id).onclick=()=>{
  const slow=id==='slow'
  $('#slow').ariaPressed=String(slow)
  $('#fast').ariaPressed=String(!slow)
  canvas.hidden=!slow
  video.style.opacity=slow?0:1
  last=-1
  if(video.paused)video.play()
}
const range=$('#ms'), hz=24e6/562/692
function timing(){
  let t=+range.value, n=Math.ceil(t*hz/1000)
  $('#time').textContent=t.toFixed(1)+' ms'
  $('#fps').textContent=(hz/n).toFixed(2)+' fps'
  $('#period').textContent=n+'周期で1枚'
  $('#ticks').innerHTML=Array.from({length:6},(_,i)=>'<span class="'+(i%n?'repeat':'lit')+'"></span>').join('')
  $('.small span').textContent='水色が新しい絵'
}
range.oninput=timing
for(const b of document.querySelectorAll('.presets button'))b.onclick=()=>{range.value=parseFloat(b.textContent);timing()}
timing()
for(const [name,a,b] of [['背景',7.8,7.8],['粒子',1.7,.53],['触手',15.5,6.8],['口腕',41.8,8.8],['傘と光',29.5,10.1]]){
 $('#bars').innerHTML+='<div class="meter"><b>'+name+'</b>'+[a,b].map(x=>'<i style="width:'+x/41.8*100+'%"></i><span>'+x.toFixed(2)+'</span>').join('')+'</div>'
}
const img=$('.split img'), line=$('#line')
function weights(){
 const c=document.createElement('canvas')
 c.width=c.height=480
 const g=c.getContext('2d')
 g.drawImage(img,0,0)
 const d=g.getImageData(0,0,480,480).data
 let sum=[0]
 for(let y=0;y<480;y++){
   let w=0
   for(let i=y*1920;i<(y+1)*1920;i+=4)w+=6+Math.max(0,d[i+1]-24)
   sum.push(sum[y]+w)
 }
 function show(){
   const n=+line.value, percent=Math.round(100*sum[n]/sum[480])
   $('#divide').style.height=n/4.8+'%'
   $('#lines').textContent=n+' 行目'
   $('#load').textContent='計算量の比率　上 '+percent+'%　下 '+(100-percent)+'%'
 }
 line.oninput=show
 $('#balance').onclick=()=>{line.value=sum.findIndex(x=>x>=sum[480]/2);show()}
 show()
}
if(img.complete)weights()
else img.onload=weights
let phase=0
function cycle(){
 $('#stage').textContent='フレーム '+(phase+1)
 $('#buffers').innerHTML=['A','B','C'].map((x,i)=>{
 const j=(i+2*phase)%3
 return '<div class="slot '+['lcd','paint','prep'][j]+'"><div><b>'+x+' · '+['液晶','CPU','PPA'][j]+'</b>'+['表示中','描画中','背景を拡大中'][j]+'</div></div>'
 }).join('')
}
$('#next').onclick=()=>{phase++;cycle()}
cycle()
for(const [step,v,f] of [['初期版',10,'9.7〜10.3'],['傘・口腕・触手の計算を削減',20.8],['2コアで描画、DMAで転送',31.1],['分担を調整し、小さなクラゲを簡略化',61.65,'61.6〜61.7'],['連続回転・電池表示を追加',61.71]]){
 $('#results').innerHTML+='<div class="score"><div class="row">'+step+'<b>'+(f||v)+' fps</b></div><i style="width:'+100*v/61.71+'%"></i></div>'
}
