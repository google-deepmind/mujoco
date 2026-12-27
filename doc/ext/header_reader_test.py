# Copyright 2022 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
# ==============================================================================
"""Tests for MuJoCo API header reader."""

import os
import sys
import textwrap

from absl.testing import absltest
from absl.testing import parameterized

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
  import header_reader  # pyrefly: ignore[missing-import]
except ImportError:
  raise

_EXAMPLE = """
//------- My favorite section --------

// My function
MJAPI void mj_function(int a, int b);

// My other function
// This one has multiple lines
MJAPI const char* mj_other_function(int a, int b,
                                    const char* a);

typedef enum mjEnum_ {
  mjVALUE1 // Some value
  mjVALUE2 // Some other value
} mjEnum;

struct mjStruct_ {
  int value1 // Some value
  int value2 // Some other value
};
typedef struct mjStruct_ mjStruct;
// My favorite struct
typedef struct mjStruct2_ {
  int value1 // Another value
  int value2 // More more value
} mjStruct2;

MJAPI void mj_no_doc(int a, void* b);

// My array
const char* mjTESTSTRING[mjNTEST] = {
  "Value1",
  "Value2"
};

//------------ MJAPI FUNCTIONS --------------

void mj_stripped(int a, int b,
                 int c);
"""

_API = header_reader.read([f'{line}\n' for line in _EXAMPLE.split('\n')])


class MuJoCoApiGeneratorTest(parameterized.TestCase):

  def test_enums_line_numbers(self):
    self.assertEqual(_API['mjEnum'].start, 12)
    self.assertEqual(_API['mjEnum'].end, 15)

  def test_structs_line_numbers(self):
    self.assertEqual(_API['mjStruct'].start, 17)
    self.assertEqual(_API['mjStruct'].end, 21)

  def test_structs2_line_numbers(self):
    self.assertEqual(_API['mjStruct2'].start, 23)
    self.assertEqual(_API['mjStruct2'].end, 26)

  def test_function_line_numbers(self):
    self.assertEqual(_API['mj_function'].start, 5)
    self.assertEqual(_API['mj_function'].end, 5)

  def test_function_code(self):
    self.assertEqual(
        _API['mj_function'].code, 'void mj_function(int a, int b);\n'
    )

  def test_function_section(self):
    self.assertEqual(_API['mj_function'].section, 'My favorite section')

  def test_function_doc(self):
    self.assertEqual(_API['mj_function'].doc, 'My function\n')

  def test_multi_line_doc(self):
    self.assertEqual(
        _API['mj_other_function'].doc,
        'My other function\n\nThis one has multiple lines\n',
    )

  def test_multi_line_function(self):
    self.assertEqual(_API['mj_other_function'].start, 9)
    self.assertEqual(_API['mj_other_function'].end, 10)

  def test_no_doc_function(self):
    self.assertEqual(_API['mj_no_doc'].start, 28)
    self.assertEqual(_API['mj_no_doc'].end, 28)

  def test_array_line_numbers(self):
    self.assertEqual(_API['mjTESTSTRING'].start, 31)
    self.assertEqual(_API['mjTESTSTRING'].end, 34)

  def test_array_code(self):
    self.assertEqual(
        _API['mjTESTSTRING'].code,
        'const char* mjTESTSTRING[mjNTEST] = {\n  "Value1",\n  "Value2"\n};\n',
    )

  def test_array_doc(self):
    self.assertEqual(_API['mjTESTSTRING'].doc, 'My array\n')

  def test_stripped_functions(self):
    self.assertEqual(_API['mj_stripped'].start, 38)

  def test_parse_functions_false(self):
    api_no_fn = header_reader.read(
        [f'{line}\n' for line in _EXAMPLE.split('\n')], parse_functions=False
    )
    self.assertNotIn('mj_function', api_no_fn)
    self.assertIn('mjTESTSTRING', api_no_fn)
    self.assertIn('mjEnum', api_no_fn)

  def test_mjrfapi_declarations(self):
    snippet = textwrap.dedent("""\
        //------- Filament API --------

        // Destroy context
        MJRFAPI void mjrf_destroyContext(mjrfContext* ctx);

        // Render a frame
        MJRFAPI mjrfFrameHandle mjrf_render(mjrfContext* ctx,
                                            const mjrfRenderRequest* req);

        // Filament string array
        MJRFAPI const char* mjRFTESTSTRING[2] = {
          "OpenGL",
          "Vulkan"
        };
        """)
    api = header_reader.read([f'{line}\n' for line in snippet.split('\n')])
    self.assertEqual(
        api['mjrf_destroyContext'].code,
        'void mjrf_destroyContext(mjrfContext* ctx);\n',
    )
    self.assertEqual(
        api['mjrf_render'].code,
        'mjrfFrameHandle mjrf_render(mjrfContext* ctx,\n'
        '                            const mjrfRenderRequest* req);\n',
    )
    self.assertIn('mjRFTESTSTRING', api)
    self.assertEqual(api['mjRFTESTSTRING'].doc, 'Filament string array\n')


if __name__ == '__main__':
  absltest.main()
