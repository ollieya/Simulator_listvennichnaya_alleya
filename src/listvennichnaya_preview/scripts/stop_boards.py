"""Typeset the project stop boards from the route configuration."""
import json
from pathlib import Path
from PyQt5.QtGui import QGuiApplication, QPainter, QImage, QColor, QFont

root = Path(__file__).resolve().parents[1]
stops = json.loads((root/'config/campus_route.json').read_text())['stops']
app = QGuiApplication(['boards', '-platform', 'offscreen'])
for i, stop in enumerate(stops):
    if stop.get('marker_only'):
        continue
    board = QImage(768, 1170, QImage.Format_RGB32)
    board.fill(QColor('#faf8ef'))
    pen = QPainter(board)
    pen.setRenderHint(QPainter.Antialiasing)
    def label(x,y,name,size,color='#173e36',bold=False):
        font = QFont('DejaVu Sans')
        font.setPixelSize(size)
        font.setBold(bold)
        pen.setFont(font)
        pen.setPen(QColor(color))
        pen.drawText(x,y,name)
    pen.fillRect(0,0,768,200,QColor('#173e36'))
    label(44,78,'Лиственничная аллея',48,'white',True)
    label(44,151,'Проект маршрута шаттла',36,'#ffda78')
    label(44,306,stop['name'],55,bold=True)
    pen.fillRect(71,430,8,480,QColor('#287761'))
    for j,item in enumerate(stops):
        y=430+j*120
        pen.setBrush(QColor('#f0ba42' if i==j else '#287761'))
        pen.drawEllipse(57,y-18,36,36)
        label(122,y+13,item['name'],36,bold=i==j)
        label(589,y+12,str(item['station_from_S1_m']-stops[0]['station_from_S1_m'])+' м',30)
    label(44,1080,'Расстояние от западного входа',36)
    pen.end()
    dest=root/'models/listvennichnaya_preview_environment/materials/textures'
    assert board.save(str(dest/('route_sign_'+stop['id']+'.png')))
