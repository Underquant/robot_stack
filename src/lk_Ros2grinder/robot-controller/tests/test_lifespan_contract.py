import ast
import unittest
from pathlib import Path


class LifespanContractTest(unittest.TestCase):
    def test_lifespan_keeps_asynccontextmanager_decorator(self):
        source_path = Path(__file__).resolve().parents[1] / "app" / "lifespan.py"
        tree = ast.parse(source_path.read_text(encoding="utf-8"))

        functions = {
            node.name: node
            for node in tree.body
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        }
        lifespan = functions["lifespan"]
        decorators = {
            decorator.id
            for decorator in lifespan.decorator_list
            if isinstance(decorator, ast.Name)
        }

        self.assertIn("asynccontextmanager", decorators)
        self.assertFalse(functions["_warm_current_map_nav_cache"].decorator_list)
        self.assertFalse(functions["_generate_map_thumbnails_in_background"].decorator_list)

    def test_lifespan_does_not_wait_for_thumbnail_generation(self):
        source_path = Path(__file__).resolve().parents[1] / "app" / "lifespan.py"
        tree = ast.parse(source_path.read_text(encoding="utf-8"))
        lifespan = next(
            node
            for node in tree.body
            if isinstance(node, ast.AsyncFunctionDef) and node.name == "lifespan"
        )

        awaited_to_thread_calls = []
        scheduled_background_tasks = []
        for node in ast.walk(lifespan):
            if not isinstance(node, ast.Call):
                continue
            func = node.func
            if not isinstance(func, ast.Attribute):
                continue
            if func.attr == "to_thread":
                awaited_to_thread_calls.extend(node.args)
            elif func.attr == "create_task" and node.args:
                scheduled_background_tasks.append(node.args[0])

        self.assertFalse(
            any(
                isinstance(call, ast.Call)
                and isinstance(call.func, ast.Name)
                and call.func.id == "generate_all_thumbnails"
                for call in awaited_to_thread_calls
            )
        )
        self.assertTrue(
            any(
                isinstance(task, ast.Call)
                and isinstance(task.func, ast.Name)
                and task.func.id == "_generate_map_thumbnails_in_background"
                for task in scheduled_background_tasks
            )
        )


if __name__ == "__main__":
    unittest.main()
