"""Instruction templates for the colour pick-and-place task (English and Korean)."""

CANONICAL = 'Pick up the {color} cube and place it on the green square.'

KOREAN_COLOR = {'red': '빨간', 'blue': '파란'}

TEMPLATES = [
    CANONICAL,
    'Put the {color} cube on the green square.',
    'Move the {color} block onto the green pad.',
    'Grab the {color} cube and set it down on the green square.',
    'Place the {color} block on the green target.',
    'Pick the {color} one and drop it on the green square.',
    '{ko} 블록을 초록 칸에 놓아줘.',
    '{ko} 큐브를 집어서 초록색 칸 위에 올려줘.',
    '{ko} 거 집어서 초록 칸으로 옮겨.',
]


def render(template, color):
    return template.format(color=color, ko=KOREAN_COLOR[color])


def canonical(color):
    return render(CANONICAL, color)


def sample(rng, color):
    return render(TEMPLATES[int(rng.integers(len(TEMPLATES)))], color)
