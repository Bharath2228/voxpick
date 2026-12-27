from order_parser import ALL, parse_order, spoken
import pytest


@pytest.mark.parametrize('text, order', [
    ('two coffee cans and a tea box', [('coffee_can', 2), ('tea_box', 1)]),
    ('Pack 2 coffee cans, 1 tea box and a jar.',
     [('coffee_can', 2), ('tea_box', 1), ('coffee_jar', 1)]),
    ('can you pack a can please', [('coffee_can', 1)]),
    ('Can I have two cans of coffee and three boxes of tea?', [('coffee_can', 2), ('tea_box', 3)]),
    ('a couple of coffee jars', [('coffee_jar', 2)]),
    ('put a nesquik in the box', [('chocolate_powder', 1)]),
    ('pack the chocolate powder in a box', [('chocolate_powder', 1)]),
    ('a tea box and another tea box', [('tea_box', 2)]),
    ('coffee jar', [('coffee_jar', 1)]),
    ('pack all the tea boxes', [('tea_box', ALL)]),
    ('pack the tea boxes', [('tea_box', ALL)]),
    ('sort out the tea boxes', [('tea_box', ALL)]),
    ('sort', [('', ALL)]),
    ('clean up the table', [('', ALL)]),
    ('pack everything', [('', ALL)]),
    ('pack all', [('', ALL)]),
])
def test_reads_the_order(text, order):
    assert parse_order(text) == (order, None)


@pytest.mark.parametrize('text, part_of_question', [
    ('two coffee cans and a banana', 'banana'),
    ('everything except the jar', 'except'),
    ('no tea boxes', 'no'),
    ('0 tea boxes', '0'),
    ('two coffees', 'coffees'),
    ('a coffee', 'cans or coffee jars'),
    ('coffee cans and a tea box', 'How many coffee cans'),
    ('two and a tea box', '2 or 1'),
    ('a tea box and two', 'of what'),
    ('two three jars', '2 or 3'),
    ('pick up the red one', 'red'),
    ('hello robot', 'No product'),
    ('', 'No product'),
])
def test_asks_instead_of_guessing(text, part_of_question):
    order, question = parse_order(text)
    assert order is None
    assert part_of_question in question


def test_spoken():
    assert spoken('tea_box', 2) == '2 tea boxes'
    assert spoken('coffee_can', 1) == '1 coffee can'
    assert spoken('coffee_jar', ALL) == 'all coffee jars'
