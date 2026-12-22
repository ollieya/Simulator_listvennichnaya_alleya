"""Осенний грунт и запечённый контактный свет в общих мировых UV.

Это статистический материал и ambient occlusion, а не карта неизвестных ремонтов.
Локальные физические отметки и дороги сохраняются.
"""
import math,random,json
import numpy as np
from PIL import Image,ImageDraw,ImageFilter

SPAN=2048.0
def materials(root):
    model=root/'models/listvennichnaya_preview_environment';tex=model/'materials/textures';scripts=model/'materials/scripts'
    rng=np.random.RandomState(192615);n=1024;y,x=np.mgrid[:n,:n]
    noise=rng.normal(0,7,(n,n));f=np.fft.fftfreq(n);r=f[:,None]**2+f[None,:]**2
    field=np.fft.ifft2(np.fft.fft2(noise)*np.exp(-r*1800)).real
    field=field/(field.std()+1e-8)
    base=np.array([114,111,76])[None,None,:]+noise[:,:,None]*.65+field[:,:,None]*np.array([9,7,3])
    im=Image.fromarray(np.uint8(np.clip(base,0,255)));draw=ImageDraw.Draw(im)
    # Fine desiccated blades and needles occupy millimetres/centimetres, not whole crowns.
    rr=random.Random(44)
    for k in range(12500):
        px=rr.randrange(n);py=rr.randrange(n);a=rr.random()*math.tau;l=rr.randint(2,12)
        c=rr.choice([(140,133,91),(111,114,72),(92,91,61),(153,139,92),(100,104,68)])
        draw.line((px,py,px+math.cos(a)*l,py+math.sin(a)*l),fill=c,width=1)
    for k in range(380):
        px=rr.randrange(n);py=rr.randrange(n);s=rr.uniform(2,7);a=rr.random()*math.tau
        points=[(px+math.cos(a+j*math.pi/2)*s*(1 if j%2==0 else .5),py+math.sin(a+j*math.pi/2)*s*(1 if j%2==0 else .5)) for j in range(4)]
        draw.polygon(points,fill=rr.choice([(117,87,46),(145,110,56),(158,125,66),(102,82,48)]))
    im.save(tex/'autumn_ground.png')
    photographed=tex/'leafy_grass_source.jpg'
    if photographed.exists():
        # A licensed photographed surface supplies leaf/blade morphology; the
        # university photographs still determine season and overall palette.
        pixels=np.asarray(Image.open(photographed).convert('RGB'),dtype=float)
        pixels=(pixels-128)*1.12+128
        pixels*=np.array([.82,.90,.82])[None,None,:]
        Image.fromarray(np.uint8(np.clip(pixels,0,255))).save(tex/'autumn_ground.png')
        (root/'docs/ground_texture_source.json').write_text(json.dumps({'asset':'Leafy Grass','author':'Charlotte Baglioni','source':'https://polyhaven.com/a/leafy_grass','license':'CC0','license_url':'https://polyhaven.com/license','original_file':'leafy_grass_source.jpg','source_surface_width_m':2,'used_tile_m':1.8,'role':'Material appearance only; not geographic evidence of the university','changes':'Reduced exposure, moderate contrast and channel balance matched visually to autumn video'},ensure_ascii=False,indent=2),encoding='utf-8')
    soil=np.array([94,80,56])[None,None,:]+rng.normal(0,8,(n,n,1))+field[:,:,None]*4
    Image.fromarray(np.uint8(np.clip(soil,0,255))).save(tex/'autumn_litter.png')
    # One extra texture unit, one pass. Ogre scale stretches the second map in metres.
    for name,tile,texture in [('autumn_lawn',1.8,'autumn_ground.png'),('asphalt_baked',6.,'asphalt_weathered.png'),('alley_asphalt',6.,'alley_asphalt.png')]:
        (scripts/(name+'.material')).write_text('''material campus/%s
{
 technique { pass {
 ambient 0.9 0.9 0.9 1
 diffuse 1 1 1 1
 specular 0 0 0 1 0
 texture_unit { texture %s
 filtering trilinear
 }
 texture_unit { texture ground_contact.png
 transform %.9f 0 0 0 0 %.9f 0 0 0 0 1 0 0 0 0 1
 colour_op modulate
 filtering bilinear
 }
 } }
}
'''%(name,texture,tile/SPAN,tile/SPAN),encoding='utf-8')
    # Replace the previous green blend material, retaining its registered name.
    (scripts/'lawn.material').write_text((scripts/'autumn_lawn.material').read_text())
    (scripts/'autumn_lawn.material').unlink()

def build(root,Mesh,add,G,terrain,bgeom,trees,spawn,write):
    tex=root/'models/listvennichnaya_preview_environment/materials/textures';n=2048
    mask=Image.new('L',(n,n),255);draw=ImageDraw.Draw(mask)
    # Repeat-equivalent world coordinates; the source scene crosses x/y zero.
    def dot(p,r,value):
        for ox in [-n,0,n]:
            for oy in [-n,0,n]:
                x=p[0]%SPAN+ox;y=p[1]%SPAN+oy
                if -r<x<n+r and -r<y<n+r:draw.ellipse((x-r,y-r,x+r,y+r),fill=value)
    for p in trees:dot(p,1.3,190)
    for geom in bgeom.values():
        for poly in geom.polygons():
            ring=poly[0]
            for ox in [-n,0,n]:
                for oy in [-n,0,n]:
                    pts=[(p[0]+ox,p[1]+oy) for p in ring]
                    if min(p[0] for p in pts)<n and max(p[0] for p in pts)>0 and min(p[1] for p in pts)<n and max(p[1] for p in pts)>0:draw.polygon(pts,fill=185)
    c,s=math.cos(spawn['yaw']),math.sin(spawn['yaw']);p=[spawn['x'],spawn['y']]
    points=[(p[0]+a*c-b*s,p[1]+a*s+b*c) for a,b in [(-2.2,-.9),(2.2,-.9),(2.2,.9),(-2.2,.9)]]
    draw.polygon(points,fill=125)
    mask=mask.filter(ImageFilter.GaussianBlur(.9))
    rng=np.random.RandomState(1512);small=Image.fromarray(np.uint8(rng.uniform(221,255,(64,64))))
    macro=np.array(small.resize((n,n),Image.Resampling.BICUBIC if hasattr(Image,'Resampling') else Image.BICUBIC).filter(ImageFilter.GaussianBlur(12)))
    pixels=np.minimum(np.array(mask),macro);Image.fromarray(np.flipud(pixels)).convert('RGB').save(tex/'ground_contact.png')
    litter=Mesh();blades=[Mesh(),Mesh()];rng=random.Random(155)
    for index,p in enumerate(trees):
        if p[0]>470 or p[0]<-50:continue
        radius=rng.uniform(.7,1.4);ring=[]
        for j in range(13):
            a=j*math.tau/12;r=radius*rng.uniform(.76,1.15);ring.append([p[0]+math.cos(a)*r,p[1]+math.sin(a)*r])
        ring[-1]=ring[0];shape=G.polygon([ring]).inter(terrain)
        if not shape.empty:litter.surface(shape,.004)
        for k in range(24):
            a=rng.random()*math.tau;r=rng.uniform(1.4,2.4);x,y=p[0]+math.cos(a)*r,p[1]+math.sin(a)*r
            if G.point([x,y]).distance(terrain)>1e-6:continue
            h=rng.uniform(.05,.13);w=.008;dx,dy=math.cos(a)*w,math.sin(a)*w
            blades[k%2].tri([x-dx,y-dy,.006],[x+dx,y+dy,.006],[x+dx*.7,y+dy*.7,h])
    # Contact map already blends trunk bases into the ground. Opaque discs looked
    # like repeated cutouts in the first Gazebo inspection, so do not overlay them.
    for i,color in enumerate([(.42,.41,.27,1),(.48,.43,.28,1)]):add('dry_grass_blades_'+str(i),blades[i],color,False,shadows=False)
    write(root/'docs/ground_completion_audit.json',{'method':'Shared multiscale autumn texture, world-space contact occlusion and sparse batched grass','ground_material':'CC0 Leafy Grass by Charlotte Baglioni with procedural fallback; see ground_texture_source.json','repair_locations_invented':False,'tree_base_patches':'Blended contact texture; opaque discs removed after Gazebo inspection','physics_changed':False,'grass_triangles':sum(len(m.v)//3 for m in blades)})
