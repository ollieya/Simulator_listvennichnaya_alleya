#!/usr/bin/env python3
"""Бесшовный асфальт в метрическом масштабе; статистическая реконструкция фактуры."""
from pathlib import Path
import json, math
import numpy as np
from PIL import Image

def generate(root):
    rng=np.random.RandomState(211214);n=1024
    noise=rng.normal(size=(n,n))
    freq=np.fft.fftfreq(n)
    radius=np.sqrt(freq[:,None]**2+freq[None,:]**2)
    spectrum=np.fft.fft2(noise)
    def field(scale):
        v=np.fft.ifft2(spectrum*np.exp(-(radius*scale)**2)).real
        return v/(v.std()+1e-8)
    # Periodic spectral fields have no painted seams or repeated crack symbols.
    coarse=field(120)*2.1+field(35)*1.8
    grain=rng.normal(0,4.0,(n,n))+field(3)*2.5
    aggregate=(rng.random((n,n))>.985)*rng.uniform(4,17,(n,n))
    value=coarse+grain+aggregate
    rgb=np.stack([100+value,103+value,102+value],axis=2)
    texture=root/'models/listvennichnaya_preview_environment/materials/textures/asphalt_weathered.png'
    Image.fromarray(np.uint8(np.clip(rgb,0,255)),'RGB').save(texture,optimize=True)
    # Finer, cooler aggregate for the main alley only. Keep the shared
    # asphalt texture unchanged for the rest of the map.
    road_value=.31*coarse+.91*grain+1.25*aggregate
    road_rgb=road_value[:,:,None]+np.array([91,94,97])[None,None,:]
    Image.fromarray(np.uint8(np.clip(road_rgb,0,255)),'RGB').save(texture.parent/'alley_asphalt.png',optimize=True)
    concrete=np.asarray(Image.open(texture.parent/'concrete.png').convert('RGB'),dtype=float)
    concrete=(concrete-128)*.86+128-30
    Image.fromarray(np.uint8(np.clip(concrete,0,255)),'RGB').save(texture.parent/'alley_concrete.png',optimize=True)
    plaster=rng.normal(0,1.3,(128,256))
    rgb=np.stack([219+plaster,204+plaster,172+plaster],axis=2)
    Image.fromarray(np.uint8(np.clip(rgb,0,255)),'RGB').save(texture.parent/'plain_plaster.png',optimize=True)
    nbrick=512;brick=np.empty((nbrick,nbrick,3),dtype=float)
    for y in range(nbrick):
        row=y//16;shift=32*(row%2)
        for x in range(nbrick):
            mortar=(y%16)<2 or ((x+shift)%64)<2
            variation=3*math.sin(row*1.73+int((x+shift)/64)*2.71)
            brick[y,x]=np.array([115,106,94] if mortar else [153+variation,78+variation,59+variation])+rng.normal(0,1.8,3)
    Image.fromarray(np.uint8(np.clip(brick,0,255)),'RGB').save(texture.parent/'weathered_red_brick.png',optimize=True)
    (root/'docs/materials_audit.json').write_text(json.dumps({'texture':texture.name,'pixels':[n,n],'tile_m':6,'method':'Периодический спектральный шум, зерно и слабые тональные поля','source':'IMG_6012/6013: тип и тон асфальта; положение отдельных ремонтов не восстановлено','license':'CC0 — процедурная фактура проекта','normal_mapping':'Не включён: проверенный Gazebo Classic material без неподтверждённой PBR-схемы'},ensure_ascii=False,indent=2),encoding='utf-8')

if __name__=='__main__':generate(Path(__file__).resolve().parents[1])
