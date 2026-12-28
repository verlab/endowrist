# endowrist

Modelos de instrumentos EndoWrist para MuJoCo e URDF, com controle cinemático e dinâmico. Mantido pelo [VeRLab/UFMG](https://github.com/verlab), a partir do trabalho de Yuri Nunes em [yuri-nunes0/endowrist](https://github.com/yuri-nunes0/endowrist).

![Punho e carcaça do modelo](docs/render.jpg)

| Instrumento | Arquivos | Geometria |
|---|---|---|
| **Cadiere Forceps 471049** (da Vinci Xi), principal | `mjmodel.xml`, `urdf/`, `meshes/`, `cad/` | CAD feito a partir de fotos do instrumento |
| Large Needle Driver 420006 (da Vinci S/Si) | `models/420006/` | Primitivas; modelo original do repositório |

## Início rápido

```bash
python3 -m venv env && source env/bin/activate
pip install mujoco numpy
python testar_modelo.py                       # verificação, sem abrir janela
python -m mujoco.viewer --mjcf=mjmodel.xml    # visualizador
python kine_control.py                        # cinemática direta (DH) x MuJoCo
python dyna_control.py                        # torques articulares
```

No macOS, use `mjpython` no lugar de `python` para `kine_control.py` e `dyna_control.py`.

O URDF está em `urdf/endowrist_471049.urdf`. As malhas usam caminhos relativos (`../meshes`). Para uso no ROS, troque por `package://<pacote>/meshes`.

## Juntas

| Junta | Limites | Observação |
|---|---|---|
| `roll` | ±260° | Rotação da haste |
| `wrist_pitch` | ±80° | |
| `wrist_yaw` | ±80° | 9,1 mm depois do pitch |
| `jaw` | -20° a 80° | Abertura total; `jaw_1` = +0,5 `jaw`, `jaw_2` = -0,5 `jaw` |

O MJCF tem ainda `pos_x`, `pos_y` e `pos_z`, que posicionam a base e são fixadas pelos scripts. O site `gripper_tip` marca a ponta, a 19,3 mm do eixo de yaw. No visualizador, o grupo 2 é a malha visual e o grupo 3, a colisão.

## Controladores

- **`kine_control.py`**: posição da ponta por transformações homogêneas e parâmetros de Denavit-Hartenberg, comparada com o `gripper_tip` do MuJoCo.
- **`dyna_control.py`**: torques a partir de posição, velocidade e aceleração, com matriz de inércia, termos de bias e forças passivas do MuJoCo.

## Como a geometria foi obtida

![Foto e modelo](docs/foto_x_modelo.jpg)

Quinze fotos do instrumento serviram de referência. As dimensões da carcaça e a posição dos discos vêm de um ajuste de feixes com 25 pontos em 8 delas, usando as bordas da haste como cilindro. O erro médio de reprojeção por foto ficou entre 1,0 e 2,7 px, em imagens de 2000 px. O punho e as mandíbulas foram medidos em fotos aproximadas. Abaixo, os contornos do modelo sobre duas fotos:

![Contornos do modelo sobre as fotos](docs/sobreposicao.jpg)

| Grandeza | Valor | Incerteza ou origem |
|---|---|---|
| Diâmetro da haste | 8,46 mm | **Hipótese de escala, ainda não medida.** As outras dimensões escalam com ela |
| Pitch a yaw | 9,1 mm | 9,0 a 9,2 mm nas fotos |
| Yaw à ponta | 19,3 mm | 19,0 e 19,4 mm nas fotos |
| Face da carcaça ao eixo de pitch | 532 mm | Desvio-padrão de cerca de 9 mm |
| Carcaça | 79 x 46,4 x 57 mm | |

## Limitações

- As massas do punho e das mandíbulas vêm do volume do CAD e de densidades assumidas (aço 7900, haste 1600 kg/m³). A carcaça não tem massa atribuída.
- Limites, amortecimento e armadura das juntas foram herdados do modelo 420006, não identificados no instrumento.
- Cabos, polias e discos são visuais: a transmissão por cabos não é simulada.
- As peças do instrumento não colidem entre si, só com objetos externos.

## Diferenças em relação ao modelo 420006

- O 420006 tem 12 contatos internos na pose zero, entre punho e mandíbula, o que altera os torques.
- Nele, `boundmass="0.01"` impõe pelo menos 10 g por corpo. No 471049 cada mandíbula tem 0,88 g.

## Regerar malhas e URDF

```bash
pip install cadquery trimesh scipy
python cad/build_cadiere.py    # malhas OBJ, STEP e GLB
python cad/gerar_urdf.py       # URDF a partir do mjmodel.xml
```

Os parâmetros ficam no topo de `cad/build_cadiere.py`. Se mudar `L_PIVOT`, `PY` ou `TIP`, atualize também as posições no `mjmodel.xml` e em `kine_control.py`.

## Créditos

Estrutura cinemática derivada de [jhu-dvrk/dvrk_model](https://github.com/jhu-dvrk/dvrk_model), licença MIT (`LICENSE-dvrk_model`). Projeto acadêmico, sem vínculo com a Intuitive Surgical; EndoWrist e da Vinci são marcas dela.
